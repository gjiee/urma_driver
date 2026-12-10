// SPDX-License-Identifier: GPL-2.0+
#include <linux/dma-buf.h>
#include <linux/dma-resv.h>
#include <linux/iommu.h>
#include <linux/jiffies.h>
#include <linux/kallsyms.h>
#include <linux/slab.h>
#include <linux/module.h>
#include <linux/overflow.h>
#include <linux/scatterlist.h>
#include <linux/ummu_core.h>
#include <linux/limits.h>
#include "udma_common.h"
#include "udma_ctx.h"
#include "udma_seg_tree.h"
#include "udma_segment.h"

#if defined(CONFIG_UMMU_MATT_PHYS_SG) && IS_ENABLED(CONFIG_DMA_SHARED_BUFFER)

struct udma_dmabuf_segment {
	struct list_head node;
	struct udma_segment *segment;
	struct dma_buf *buffer;
	struct dma_buf_attachment *attachment;
	struct sg_table *dma_sgt;
	struct sg_table phys_sgt;
	size_t local_mapped;
	size_t remote_mapped;
	u32 remote_tid;
};

static void udma_dmabuf_move_notify(struct dma_buf_attachment *attachment)
{
	/* Only static exporters are accepted. The attachment holds the pin. */
}

static const struct dma_buf_attach_ops udma_dmabuf_attach_ops = {
	.allow_peer2peer = true,
	.move_notify = udma_dmabuf_move_notify,
};

static void udma_dmabuf_release(struct udma_dmabuf_segment *memory)
{
	sg_free_table(&memory->phys_sgt);
	if (memory->dma_sgt)
		dma_buf_unmap_attachment_unlocked(memory->attachment, memory->dma_sgt,
						 DMA_BIDIRECTIONAL);
	if (memory->attachment)
		dma_buf_detach(memory->buffer, memory->attachment);
	if (memory->buffer)
		dma_buf_put(memory->buffer);
	kfree(memory);
}

/* Attachment addresses belong to the UB importer's DMA domain. The
 * MATT phys-SG interface consumes the resulting MMIO physical addresses.
 */
static int udma_dmabuf_phys_sg(struct udma_dmabuf_segment *memory,
			     struct iommu_domain *domain, u64 offset, size_t bytes)
{
	struct scatterlist *dma, *phys;
	u64 covered = 0;
	size_t left = bytes;
	unsigned int count = 0;
	int i, ret;

	if (!memory->dma_sgt->sgl || !memory->dma_sgt->nents ||
	    memory->dma_sgt->nents > memory->dma_sgt->orig_nents)
		return -EINVAL;

	ret = sg_alloc_table(&memory->phys_sgt, memory->dma_sgt->nents, GFP_KERNEL);
	if (ret)
		return ret;

	phys = memory->phys_sgt.sgl;
	for_each_sgtable_dma_sg(memory->dma_sgt, dma, i) {
		u64 next, start, span, pos;
		dma_addr_t iova = sg_dma_address(dma);
		size_t len = sg_dma_len(dma);
		phys_addr_t pa;

		if (sg_dma_is_bus_address(dma) || !len ||
		    !PAGE_ALIGNED(iova) || !PAGE_ALIGNED(len) ||
		    check_add_overflow(covered, len, &next) ||
		    next > memory->buffer->size || iova > (dma_addr_t)~0 - len)
			return -EINVAL;
		if (next <= offset) {
			covered = next;
			continue;
		}
		start = max(covered, offset) - covered;
		span = min_t(u64, next - covered - start, left);
		iova += start;
		pa = iommu_iova_to_phys(domain, iova);
		if (!pa || !PAGE_ALIGNED(pa) || pa > PHYS_ADDR_MAX - span)
			return -ERANGE;
		for (pos = PAGE_SIZE; pos < span; pos += PAGE_SIZE) {
			if (iommu_iova_to_phys(domain, iova + pos) != pa + pos)
				return -ERANGE;
		}

		sg_set_page(phys, NULL, span, 0);
		sg_dma_address(phys) = pa;
		sg_dma_len(phys) = span;
		phys = sg_next(phys);
		count++;
		covered = next;
		left -= span;
		if (!left)
			break;
	}

	if (left)
		return -ERANGE;
	memory->phys_sgt.nents = count;
	return 0;
}

static int udma_dmabuf_import(struct udma_dmabuf_segment *memory, struct device *dev,
			      int fd, u64 offset, size_t len)
{
	struct iommu_domain *default_domain, *domain;
	struct iommu_group *group;
	char exporter[KSYM_SYMBOL_LEN];
	struct sg_table *sgt;
	long waited;
	u64 end;

	if (!dev || !dev->bus || strcmp(dev->bus->name, "ub"))
		return -EOPNOTSUPP;
	group = iommu_group_get(dev);
	if (!group)
		return -EOPNOTSUPP;
	domain = iommu_get_domain_for_dev(dev);
	default_domain = iommu_group_default_domain(group);
	iommu_group_put(group);
	if (!domain || domain != default_domain || !domain->ops || !domain->ops->iova_to_phys ||
	    (domain->type != IOMMU_DOMAIN_DMA && domain->type != IOMMU_DOMAIN_DMA_FQ))
		return -EOPNOTSUPP;

	memory->buffer = dma_buf_get(fd);
	if (IS_ERR(memory->buffer)) {
		int ret = PTR_ERR(memory->buffer);

		memory->buffer = NULL;
		return ret;
	}
	if (check_add_overflow(offset, len, &end) || end > memory->buffer->size)
		return -ERANGE;
	/* The verified static MetaX map callback produces UB resource
	 * mappings of the exporter-validated GPU aperture.
	 */
	if (dma_buf_is_dynamic(memory->buffer) || !memory->buffer->ops->map_dma_buf)
		return -EOPNOTSUPP;
	sprint_symbol_no_offset(exporter, (unsigned long)memory->buffer->ops->map_dma_buf);
	if (strcmp(exporter, "metax_dmabuf_map [metax]"))
		return -EOPNOTSUPP;

	waited = dma_resv_wait_timeout(memory->buffer->resv, DMA_RESV_USAGE_READ,
				       true, msecs_to_jiffies(5000));
	if (waited <= 0)
		return waited ? (int)waited : -ETIMEDOUT;

	memory->attachment = dma_buf_dynamic_attach(memory->buffer, dev, &udma_dmabuf_attach_ops, NULL);
	if (IS_ERR(memory->attachment)) {
		int ret = PTR_ERR(memory->attachment);

		memory->attachment = NULL;
		return ret;
	}
	if (!memory->attachment->peer2peer || !memory->attachment->sgt)
		return -EOPNOTSUPP;
	sgt = dma_buf_map_attachment_unlocked(memory->attachment, DMA_BIDIRECTIONAL);
	if (IS_ERR(sgt))
		return PTR_ERR(sgt);

	memory->dma_sgt = sgt;
	if (iommu_get_domain_for_dev(dev) != domain)
		return -EOPNOTSUPP;
	return udma_dmabuf_phys_sg(memory, domain, offset, len);
}

static int udma_dmabuf_unmap_range(const struct ummu_matt_domain *domain,
				 struct iommu_domain *local, u64 addr, size_t len)
{
	struct ummu_matt_domain target = *domain;
	u64 pos;
	int ret;

	ret = ummu_sva_matt_unmap_phys_sg(&target, addr, len);
	if (ret == -ENODEV || ret == -ENOENT)
		return local ? ret : 0;
	if (!local || (ret && ret != -EFAULT))
		return ret;

	/* Check local leaves after a short unmap before dropping the pin.
	 * Token TIDs are revoked by the same helper, which verifies the
	 * unmapped extent. On a short remote unmap, keep the backing pinned.
	 */
	for (pos = addr; pos < addr + len; pos += PAGE_SIZE) {
		if (iommu_iova_to_phys(local, pos) &&
		    (iommu_unmap(local, pos, PAGE_SIZE) != PAGE_SIZE ||
		     iommu_iova_to_phys(local, pos)))
			return -EFAULT;
	}
	return 0;
}

static int udma_dmabuf_map_range(struct udma_dmabuf_segment *memory,
			       struct ummu_matt_domain *target, int prot,
			       size_t *mapped)
{
	struct scatterlist *sg;
	u64 addr = memory->segment->addr;
	int i, ret;

	for_each_sgtable_dma_sg(&memory->phys_sgt, sg, i) {
		struct scatterlist phys;
		struct sg_table single = { .sgl = &phys, .nents = 1, .orig_nents = 1 };
		size_t bytes = sg_dma_len(sg);

		sg_init_table(&phys, 1);
		sg_set_page(&phys, NULL, bytes, 0);
		sg_dma_address(&phys) = sg_dma_address(sg);
		sg_dma_len(&phys) = bytes;
		ret = ummu_sva_matt_map_phys_sg(target, addr + *mapped, &single, prot);
		if (ret) {
			/* The helper can return EFAULT after installing this entry
			 * and failing its readback. Include it in rollback.
			 */
			if (ret == -EFAULT)
				*mapped += bytes;
			return ret;
		}
		*mapped += bytes;
	}
	return 0;
}

static int udma_dmabuf_unmap(struct udma_context *ctx,
			    struct udma_dmabuf_segment *memory)
{
	struct ummu_matt_domain target = {
		.l_tid = ctx->tid, .r_tid = UMMU_INVALID_TID, .mm = ctx->mm,
	};
	u64 addr = memory->segment->addr;
	int local_ret = 0, remote_ret = 0;

	if (memory->local_mapped) {
		struct iommu_domain *local = iommu_get_domain_for_dev(ctx->ummu_dev);

		local_ret = udma_dmabuf_unmap_range(&target, local, addr, memory->local_mapped);
		if (!local_ret)
			memory->local_mapped = 0;
	}
	if (memory->remote_mapped) {
		target.l_tid = UMMU_INVALID_TID;
		target.r_tid = memory->remote_tid;
		remote_ret = udma_dmabuf_unmap_range(&target, NULL, addr, memory->remote_mapped);
		if (!remote_ret)
			memory->remote_mapped = 0;
	}
	return local_ret ?: remote_ret;
}

bool udma_dmabuf_overlaps(struct udma_context *ctx, u64 addr, u64 len)
{
	struct udma_dmabuf_segment *memory;

	lockdep_assert_held(&ctx->seg_tree->lock);
	list_for_each_entry(memory, &ctx->seg_tree->dmabuf_segments, node) {
		struct udma_segment *seg = memory->segment;

		if (addr < seg->addr + seg->length && seg->addr < addr + len)
			return true;
	}
	return false;
}

int udma_dmabuf_register(struct udma_context *ctx, struct device *dev,
			struct udma_segment *seg, u32 tid, int fd, u64 offset)
{
	struct ummu_matt_domain target = {
		.l_tid = ctx->tid, .r_tid = UMMU_INVALID_TID, .mm = ctx->mm,
	};
	struct udma_dmabuf_segment *memory;
	struct iommu_domain *local_domain;
	u32 access = seg->core_tseg.seg.attr.bs.access;
	bool local_only = access & UBCORE_ACCESS_LOCAL_ONLY;
	u64 pos, end;
	int ret, cleanup;

	if (!ctx->dev->caps.sva_sep_mode_en || !ctx->seg_tree || !ctx->ummu_dev)
		return -EOPNOTSUPP;
	if (ctx->mm != current->mm)
		return -EPERM;
	if (!seg->addr || !seg->length || fd < 0 || !PAGE_ALIGNED(seg->addr) ||
	    !PAGE_ALIGNED(seg->length) || !PAGE_ALIGNED(offset) ||
	    check_add_overflow(seg->addr, seg->length, &end) ||
	    seg->core_tseg.seg.attr.bs.non_pin ||
	    (access & UBCORE_ACCESS_ATOMIC) ||
	    (!local_only && !(access & UBCORE_ACCESS_READ)))
		return -EINVAL;
	local_domain = ummu_core_get_domain_by_tid(ctx->ummu_dev, ctx->tid);
	if (!local_domain || local_domain != iommu_get_domain_for_dev(ctx->ummu_dev) ||
	    !local_domain->ops || !local_domain->ops->iova_to_phys ||
	    !(local_domain->pgsize_bitmap & PAGE_SIZE))
		return -EOPNOTSUPP;

	memory = kzalloc(sizeof(*memory), GFP_KERNEL);
	if (!memory)
		return -ENOMEM;
	memory->segment = seg;
	memory->remote_tid = tid;
	ret = udma_dmabuf_import(memory, dev, fd, offset, seg->length);
	if (ret)
		goto release;

	mutex_lock(&ctx->seg_tree->lock);
	ret = -EADDRINUSE;
	if (udma_dmabuf_overlaps(ctx, seg->addr, seg->length))
		goto unlock;
	for (pos = seg->addr; pos < end; pos += PAGE_SIZE) {
		if (iommu_iova_to_phys(local_domain, pos))
			goto unlock;
	}

	/* Local WQEs may use this memory as either source or destination. */
	ret = udma_dmabuf_map_range(memory, &target, IOMMU_READ | IOMMU_WRITE,
				     &memory->local_mapped);
	if (ret)
		goto rollback;
	if (!local_only && tid != ctx->tid) {
		target.l_tid = UMMU_INVALID_TID;
		target.r_tid = tid;
		ret = udma_dmabuf_map_range(memory, &target,
				IOMMU_READ | ((access & UBCORE_ACCESS_WRITE) ? IOMMU_WRITE : 0),
				&memory->remote_mapped);
		if (ret)
			goto rollback;
	}

	seg->dmabuf = memory;
	list_add(&memory->node, &ctx->seg_tree->dmabuf_segments);
	list_add(&seg->dmabuf_cleanup, &ctx->dmabuf_cleanup);
	mutex_unlock(&ctx->seg_tree->lock);
	return 0;

rollback:
	cleanup = udma_dmabuf_unmap(ctx, memory);
	if (cleanup) {
		/* A domain that cannot revoke access must not outlive its pin.
		 * Retain the mapping for context teardown to retry.
		 */
		seg->dmabuf = memory;
		list_add(&memory->node, &ctx->seg_tree->dmabuf_segments);
		list_add(&seg->dmabuf_cleanup, &ctx->dmabuf_cleanup);
		dev_err(ctx->dev->dev, "DMA-BUF MATT rollback failed: %d\n", cleanup);
		mutex_unlock(&ctx->seg_tree->lock);
		return ret;
	}
unlock:
	mutex_unlock(&ctx->seg_tree->lock);
release:
	udma_dmabuf_release(memory);
	return ret;
}

int udma_dmabuf_unregister(struct udma_context *ctx, struct udma_segment *seg)
{
	struct udma_dmabuf_segment *memory = seg->dmabuf;
	int ret;

	mutex_lock(&ctx->seg_tree->lock);
	ret = udma_dmabuf_unmap(ctx, memory);
	if (!ret) {
		list_del(&memory->node);
		list_del(&seg->dmabuf_cleanup);
	}
	mutex_unlock(&ctx->seg_tree->lock);
	if (ret)
		return ret;

	seg->dmabuf = NULL;
	udma_dmabuf_release(memory);
	return 0;
}

void udma_dmabuf_cleanup_ctx(struct udma_context *ctx)
{
	struct udma_segment *seg, *next;

	list_for_each_entry_safe(seg, next, &ctx->dmabuf_cleanup, dmabuf_cleanup) {
		if (!udma_dmabuf_unregister(ctx, seg)) {
			atomic_sub(seg->dmabuf_registered ? 2 : 1, &seg->core_tseg.token_id->use_cnt);
			kfree(seg);
			continue;
		}
		/* Persistent UMMU failure: block unload and keep the backing
		 * pinned rather than release memory that may still be reachable.
		 */
		list_del(&seg->dmabuf_cleanup);
		__module_get(THIS_MODULE);
		dev_crit(ctx->dev->dev, "DMA-BUF MATT teardown incomplete\n");
	}
}

MODULE_IMPORT_NS(DMA_BUF);
#endif
