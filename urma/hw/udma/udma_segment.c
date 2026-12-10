// SPDX-License-Identifier: GPL-2.0+
/* Copyright(c) 2025 HiSilicon Technologies CO., Ltd. All rights reserved. */

#define dev_fmt(fmt) "UDMA: " fmt

#include <linux/iommu.h>
#include <linux/slab.h>
#include <linux/ummu_core.h>
#include "udma_common.h"
#include "udma_cmd.h"
#include "udma_eid.h"
#include "udma_tid.h"
#include "udma_seg_tree.h"
#include "udma_segment.h"
/* GPU兼容测试补丁 — SP4: GPU pin/unpin 与 flag 判定，见 udma_gpu_p2p.h */
#include "udma_gpu_p2p.h"

static int udma_align_segment(struct udma_segment *seg)
{
	uint64_t end_addr;

	if (seg->addr > U64_MAX - seg->length)
		return -EINVAL;

	end_addr = PAGE_ALIGN(seg->addr + seg->length);
	seg->addr = PAGE_ALIGN_DOWN(seg->addr);
	seg->length = end_addr - seg->addr;

	return 0;
}

static int udma_pin_segment(struct ubcore_device *ub_dev, struct ubcore_seg_cfg *cfg,
			    struct udma_segment *seg, bool is_writable)
{
	struct udma_dev *udma_dev = to_udma_dev(ub_dev);
	struct udma_umem_param param;
	int ret = 0;

	param.ub_dev = ub_dev;
	param.va = seg->addr;
	param.len = seg->length;

	param.flag.bs.writable = is_writable;
	param.flag.bs.non_pin = cfg->flag.bs.non_pin;
	param.is_kernel = seg->kernel_mode;

	seg->umem = udma_umem_get(&param);
	if (IS_ERR(seg->umem)) {
		ret = PTR_ERR(seg->umem);
		dev_err(udma_dev->dev,
			"failed to get segment umem, ret = %d.\n", ret);
	}

	return ret;
}

static void udma_unpin_seg(struct udma_segment *seg, bool dirty)
{
	/*
	 * GPU SG entries use sg_page=NULL and stash the BAR PA in
	 * sg_dma_address. Host umem_release would call
	 * unpin_user_page_range_dirty_lock(NULL) and panic (NULL+8).
	 */
	if (udma_seg_is_gpu(seg)) {
		udma_gpu_unpin_seg_pages(seg);
		return;
	}
	if (!seg->core_tseg.seg.attr.bs.non_pin)
		udma_umem_release(seg->umem, seg->kernel_mode, dirty);
}

static int udma_check_seg_cfg(struct udma_dev *udma_dev, struct ubcore_seg_cfg *cfg)
{
	if (!cfg->token_id || cfg->flag.bs.access >= UDMA_SEGMENT_ACCESS_GUARD ||
	    cfg->flag.bs.token_policy >= UBCORE_TOKEN_SIGNED) {
		dev_err(udma_dev->dev,
			"error segment input, access = %d, token_policy = %d, or null key_id.\n",
			cfg->flag.bs.access, cfg->flag.bs.token_policy);
		return -EINVAL;
	}

	return 0;
}

static void udma_init_seg_cfg(struct udma_segment *seg, struct ubcore_seg_cfg *cfg)
{
	seg->core_tseg.token_id = cfg->token_id;
	seg->core_tseg.seg.token_id = cfg->token_id->token_id;
	seg->core_tseg.seg.attr.value = cfg->flag.value;
	seg->token_value = cfg->token_value.token;
	seg->token_value_valid = cfg->flag.bs.token_policy != UBCORE_TOKEN_NONE;
	seg->addr = cfg->va;
	seg->length = cfg->len;
	/*
	 * GPU兼容测试补丁 — 环节 4.1
	 * cfg->flag.value 的 GPU 标记位已在 udma_register_seg() 里根据
	 * udata->udrv_data 打好（udma_seg_ucmd_is_gpu），这里只是读出来
	 * 记到 seg->is_gpu_seg，后续 unpin / matt_map 据此分流
	 */
	seg->is_gpu_seg = udma_seg_cfg_is_gpu(cfg);
}

static int udma_u_get_seg_perm(struct ubcore_seg_cfg *cfg)
{
	bool local_only_flag = cfg->flag.bs.access & UBCORE_ACCESS_LOCAL_ONLY;
	bool atomic_flag = cfg->flag.bs.access & UBCORE_ACCESS_ATOMIC;
	bool write_flag = cfg->flag.bs.access & UBCORE_ACCESS_WRITE;
	bool read_flag = cfg->flag.bs.access & UBCORE_ACCESS_READ;

	/* After setting ACCESS_LOCAL, other operations cannot be configured. */
	if (local_only_flag && !atomic_flag && !write_flag && !read_flag)
		return UMMU_DEV_ATOMIC | UMMU_DEV_WRITE | UMMU_DEV_READ;

	/* Atomic require additional configuration of write and read. */
	if (!local_only_flag && atomic_flag && write_flag && read_flag)
		return UMMU_DEV_ATOMIC | UMMU_DEV_WRITE | UMMU_DEV_READ;

	/* Write require additional configuration of read. */
	if (!local_only_flag && !atomic_flag && write_flag && read_flag)
		return UMMU_DEV_WRITE | UMMU_DEV_READ;

	if (!local_only_flag && !atomic_flag && !write_flag && read_flag)
		return UMMU_DEV_READ;

	/* All other configurations are illegal. */
	return 0;
}

static int udma_sva_grant(struct ubcore_seg_cfg *cfg, struct iommu_sva *ksva)
{
#define UDMA_TOKEN_VALUE_INPUT 0
	struct ummu_seg_attr seg_attr = {.token = NULL, .e_bit = UMMU_EBIT_ON};
	struct ummu_token_info token_info;
	int perm;
	int ret;

	perm = udma_u_get_seg_perm(cfg);

	seg_attr.e_bit = (enum ummu_ebit_state)cfg->flag.bs.access &
			  UBCORE_ACCESS_LOCAL_ONLY;

	if (cfg->flag.bs.token_policy == UBCORE_TOKEN_NONE) {
		return iommu_sva_grant(ksva, (void *)(uintptr_t)cfg->va, cfg->len,
					    perm, (void *)&seg_attr);
	} else {
		seg_attr.token = &token_info;
		token_info.input = UDMA_TOKEN_VALUE_INPUT;
		token_info.tokenVal = cfg->token_value.token;
		ret = iommu_sva_grant(ksva, (void *)(uintptr_t)cfg->va, cfg->len,
					    perm, (void *)&seg_attr);
		token_info.tokenVal = 0;

		return ret;
	}
}

static void udma_dfx_store_seg(struct udma_dev *udma_dev,
			       struct ubcore_seg_cfg *cfg)
{
	struct udma_dfx_seg *seg;
	int ret;

	seg = (struct udma_dfx_seg *)xa_load(&udma_dev->dfx_info->seg.table,
					     cfg->token_id->token_id);
	if (seg) {
		dev_warn(udma_dev->dev, "segment already exists in DFX.\n");
		return;
	}

	seg = kzalloc(sizeof(*seg), GFP_KERNEL);
	if (!seg)
		return;

	seg->id = cfg->token_id->token_id;
	seg->ubva.va = cfg->va;
	seg->len = cfg->len;
	seg->token_value = cfg->token_value;

	write_lock(&udma_dev->dfx_info->seg.rwlock);
	ret = xa_err(xa_store(&udma_dev->dfx_info->seg.table, cfg->token_id->token_id,
			      seg, GFP_ATOMIC));
	if (ret) {
		write_unlock(&udma_dev->dfx_info->seg.rwlock);
		dev_err(udma_dev->dev, "store segment to table failed in DFX.\n");
		kfree(seg);
		return;
	}

	++udma_dev->dfx_info->seg.cnt;
	write_unlock(&udma_dev->dfx_info->seg.rwlock);
}

static void udma_dfx_delete_seg(struct udma_dev *udma_dev, uint32_t token_id,
				uint64_t va)
{
	struct udma_dfx_seg *seg;

	write_lock(&udma_dev->dfx_info->seg.rwlock);
	seg = (struct udma_dfx_seg *)xa_load(&udma_dev->dfx_info->seg.table,
					     token_id);
	if (seg && seg->id == token_id && seg->ubva.va == va) {
		xa_erase(&udma_dev->dfx_info->seg.table, token_id);
		seg->token_value.token = 0;
		kfree(seg);
		--udma_dev->dfx_info->seg.cnt;
	}
	write_unlock(&udma_dev->dfx_info->seg.rwlock);
}

static struct page *va_to_page(struct udma_dev *dev, uint64_t va)
{
	struct page *page = NULL;
	uint64_t pfn;

	if (!remap_va_to_pfn(dev, va, &pfn))
		return NULL;

	if (!pfn_valid(pfn)) {
		dev_err(dev->dev, "invalid PFN=0x%llx.\n", pfn);
		return NULL;
	}

	page = pfn_to_page(pfn);
	if (!page || PageReserved(page)) {
		dev_err(dev->dev, "invalid page structure for PFN=0x%llx.\n", pfn);
		return NULL;
	}

	return page;
}

static int udma_get_user_page(struct udma_dev *dev, struct udma_segment *seg,
			      struct vm_area_struct *vma)
{
	uint64_t page_left = udma_cal_npages(seg->addr, seg->length);
	uint64_t arr_num = PAGE_SIZE / sizeof(struct page *);
	uint64_t va = seg->addr;
	struct page **pages;
	int ret = -ENOMEM;
	uint64_t i;

	if (page_left == 0 || page_left > UINT_MAX) {
		dev_err(dev->dev, "invalid page number %llu.\n", page_left);
		return -EINVAL;
	}

	seg->first_page = va_to_page(dev, seg->addr);
	if (!seg->first_page) {
		dev_err(dev->dev, "failed to get first physical page.\n");
		return -EINVAL;
	}
	if (!PageCompound(seg->first_page)) {
		seg->first_page = va_to_page(dev, vma->vm_start);
		if (!seg->first_page)
			dev_warn(dev->dev, "failed to get first physical page of normal page.\n");
	}

	seg->umem = kzalloc(sizeof(*seg->umem), GFP_KERNEL);
	if (!seg->umem)
		return ret;

	pages = kcalloc(arr_num, sizeof(*pages), GFP_KERNEL);
	if (!pages)
		goto err_alloc_pages;

	while (page_left != 0) {
		for (i = 0; i < min_t(uint64_t, page_left, arr_num); i++) {
			pages[i] = va_to_page(dev, va);
			if (!pages[i]) {
				dev_err(dev->dev, "failed to get physical page.\n");
				ret = -EINVAL;
				goto err_tr_va;
			}

			va += PAGE_SIZE;
		}
		page_left -= i;
		ret = sg_alloc_append_table_from_pages(&seg->umem->append, pages,
						       i, 0, i * PAGE_SIZE, UINT_MAX,
						       page_left, GFP_KERNEL);
		if (ret) {
			dev_err(dev->dev, "failed to SG alloc append table, ret=%d.\n", ret);
			goto err_append;
		}
	}

	if (seg->first_page && !try_get_page(seg->first_page)) {
		dev_err(dev->dev, "failed to get_page.\n");
		ret = -EINVAL;
		goto err_get_page;
	}

	kfree(pages);

	return 0;

err_get_page:
err_append:
err_tr_va:
	sg_free_append_table(&seg->umem->append);
	kfree(pages);
err_alloc_pages:
	kfree(seg->umem);
	seg->umem = NULL;

	return ret;
}

static void udma_put_user_page(struct udma_segment *seg)
{
	if (seg->first_page)
		put_page(seg->first_page);
	sg_free_append_table(&seg->umem->append);
	kfree(seg->umem);
	seg->umem = NULL;
}

static int udma_pin_seg_pages(struct ubcore_device *ub_dev,
			      struct udma_context *ctx, struct udma_segment *seg,
			      struct ubcore_seg_cfg *cfg, int *prot)
{
	struct vm_area_struct *vma;
	int ret;

	mmap_read_lock(current->mm);
	vma = vma_lookup(current->mm, seg->addr);
	if (!vma) {
		mmap_read_unlock(current->mm);
		dev_err(ctx->dev->dev, "failed to vma_lookup.\n");
		return -EINVAL;
	}

	seg->vm_start = vma->vm_start;
	seg->vm_end = vma->vm_end;

	if (vma->vm_flags & VM_PFNMAP) {
		ret = udma_get_user_page(ctx->dev, seg, vma);
		mmap_read_unlock(current->mm);
	} else {
		mmap_read_unlock(current->mm);

		ret = udma_align_segment(seg);
		if (unlikely(ret)) {
			dev_err(ctx->dev->dev, "failed to align segment addr and length.\n");
			return ret;
		}

		ret = udma_pin_segment(ub_dev, cfg, seg, true);
		if (unlikely(ret)) {
			*prot = IOMMU_READ;
			ret = udma_pin_segment(ub_dev, cfg, seg, false);
		}
	}

	if (unlikely(ret)) {
		dev_err(ctx->dev->dev, "failed to get user page, ret = %d.\n", ret);
		return ret;
	}

	return ret;
}

static void udma_unpin_seg_pages(struct udma_segment *seg, bool dirty)
{
	if (seg == NULL)
		return;

	/*
	 * GPU: vendor unpin + sg_free. HOST: umem_release / put_user_page.
	 */
	if (udma_seg_is_gpu(seg)) {
		udma_gpu_unpin_seg_pages(seg);
		return;
	}

	if (seg->umem->va)
		udma_umem_release(seg->umem, seg->kernel_mode, dirty);
	else
		udma_put_user_page(seg);
}

/*
 * TONG @ HKSAR
 * Replace for GDR
static int udma_ioummu_remote_map(uint32_t tid, struct udma_segment *seg, int prot)
{
	return udma_ioummu_map(UMMU_INVALID_TID, tid, prot,
			       seg->addr, &(seg->umem->append.sgt));
}
*/

static int udma_ioummu_remote_map(uint32_t tid,
				  struct udma_context *ctx,
				  struct udma_segment *seg,
				  int prot)
{
	if (udma_seg_is_gpu(seg)) {
#ifdef CONFIG_UMMU_MATT_PHYS_SG
		return udma_ioummu_map_phys_sg(
			UMMU_INVALID_TID, tid, prot,
			seg->addr, &seg->umem->append.sgt,
			ctx->mm);
#else
		return -EOPNOTSUPP;
#endif
	}

	return udma_ioummu_map(
		UMMU_INVALID_TID, tid, prot,
		seg->addr, &seg->umem->append.sgt);
}

static int udma_iommu_partial_overlap_seg(struct ubcore_device *ub_dev,
					  struct udma_context *ctx,
					  struct udma_segment *seg,
					  struct ubcore_seg_cfg *cfg,
					  struct udma_range_list *pageList)
{
	struct udma_range_list_node *none_overlap_node;
	struct udma_range_list mappedList = {};
	struct udma_segment none_overlap_seg;
	int prot = IOMMU_WRITE | IOMMU_READ;
	bool dirty = false;
	int ret = 0;

	none_overlap_seg.kernel_mode = seg->kernel_mode;
	udma_init_seg_cfg(&none_overlap_seg, cfg);
	none_overlap_node = pageList->head;
	while (none_overlap_node != NULL) {
		none_overlap_seg.addr = none_overlap_node->start;
		none_overlap_seg.length = none_overlap_node->length;
		ret = udma_pin_seg_pages(ub_dev, ctx, &none_overlap_seg,
					 cfg, &prot);
		if (unlikely(ret)) {
			dev_err(ctx->dev->dev, "failed to pin none_overlap_seg, ret = %d.\n", ret);
			goto err_local_page_ping_segment;
		}

		ret = udma_ioummu_map(ctx->tid, UMMU_INVALID_TID, prot,
				      none_overlap_seg.addr,
				      &(none_overlap_seg.umem->append.sgt));
		if (unlikely(ret)) {
			dev_err(ctx->dev->dev, "failed to IOMMU map none_overlap_seg, ret = %d.\n",
				ret);
			goto err_local_page_ioummu_map;
		}

		ret = udma_range_list_rollback(&mappedList, none_overlap_node);
		if (unlikely(ret)) {
			dirty = true;
			dev_err(ctx->dev->dev, "failed to rollback list, ret = %d.\n", ret);
			goto err_local_page_ioummu_map;
		}

		udma_unpin_seg_pages(&none_overlap_seg, true);
		none_overlap_node = none_overlap_node->next;
	}

	udma_range_list_destroy(&mappedList);

	return 0;

err_local_page_ioummu_map:
	udma_unpin_seg_pages(&none_overlap_seg, dirty);
err_local_page_ping_segment:
	none_overlap_node = mappedList.head;
	while (none_overlap_node != NULL) {
		udma_ioummu_unmap(ctx->tid, UMMU_INVALID_TID,
				  none_overlap_node->start,
				  PAGE_SIZE * udma_cal_npages(none_overlap_node->start,
				  none_overlap_node->length));
		none_overlap_node = none_overlap_node->next;
	}
	udma_range_list_destroy(&mappedList);

	return ret;
}

static int udma_iommu_local_map(struct ubcore_device *ub_dev,
				struct udma_context *ctx, struct udma_segment *seg,
				struct ubcore_seg_cfg *cfg, int prot)
{
	struct udma_range_list pageList = {};
	int ret;

	mutex_lock(&ctx->seg_tree->lock);
#if defined(CONFIG_UMMU_MATT_PHYS_SG) && IS_ENABLED(CONFIG_DMA_SHARED_BUFFER)
	if (udma_dmabuf_overlaps(ctx, seg->addr, seg->length)) {
		mutex_unlock(&ctx->seg_tree->lock);
		return -EADDRINUSE;
	}
#endif
	ret = udma_seg_range_occupy(ctx, seg, &pageList);
	if (unlikely(ret)) {
		mutex_unlock(&ctx->seg_tree->lock);
		dev_err(ctx->dev->dev, "segment have invalid parameter,ret = %d.\n", ret);
		return ret;
	}

	if (pageList.head == NULL) {
		mutex_unlock(&ctx->seg_tree->lock);
		return 0;
	}
	/*
	 * TONG @ HKSAR
	 * Replace for GDR
	 * ADD extra statement for handling GPU path
	if (pageList.head->length == PAGE_ALIGN(seg->length)) {
		ret = udma_ioummu_map(ctx->tid, UMMU_INVALID_TID, prot,
				      seg->addr, &(seg->umem->append.sgt));
		if (unlikely(ret))
			dev_err(ctx->dev->dev, "IOMMU segment failed, ret = %d.\n", ret);
	} else {
		ret = udma_iommu_partial_overlap_seg(ub_dev, ctx, seg, cfg,
						     &pageList);
		if (unlikely(ret))
			dev_err(ctx->dev->dev,
				"IOMMU partial overlap segment failed, ret = %d.\n", ret);
	}
	*/
	
	if (pageList.head->length == PAGE_ALIGN(seg->length)) {
		if (udma_seg_is_gpu(seg))
		{
#ifdef CONFIG_UMMU_MATT_PHYS_SG
			ret = udma_ioummu_map_phys_sg(
				ctx->tid, UMMU_INVALID_TID, prot,
				seg->addr, &seg->umem->append.sgt,
				ctx->mm);
#else
			dev_err(ctx->dev->dev,
				"GPU MATT physical SG mapping is not enabled\n");
				ret = -EOPNOTSUPP;
#endif
		}
		else
		{
			ret = udma_ioummu_map(
				ctx->tid, UMMU_INVALID_TID, prot,
				seg->addr, &seg->umem->append.sgt);
		}

		if (unlikely(ret))
			dev_err(ctx->dev->dev,
				"IOMMU segment failed, gpu=%d ret=%d\n",
				udma_seg_is_gpu(seg), ret);
	} else if (udma_seg_is_gpu(seg)) {
	/*
	 * IF IS GPU, NO NEED IOMMU_PARTIALK_OVERLAP_SEG
	 */
		ret = -EOPNOTSUPP;
		dev_err(ctx->dev->dev,
			"GPU segment partial-overlap mapping is not supported\n");
	} else {
		ret = udma_iommu_partial_overlap_seg(
			ub_dev, ctx, seg, cfg, &pageList);

		if (unlikely(ret))
			dev_err(ctx->dev->dev,
				"IOMMU partial overlap segment failed, ret=%d\n",
				ret);
	}


	udma_range_list_destroy(&pageList);
	if (ret) {
		udma_seg_range_release(ctx, seg, &pageList);
		udma_range_list_destroy(&pageList);
	}
	mutex_unlock(&ctx->seg_tree->lock);

	return ret;
}

static void udma_seg_ioummu_unmap(
	struct udma_context *ctx,
	uint32_t l_tid,
	uint32_t r_tid,
	struct udma_segment *seg,
	uint64_t addr,
	size_t size)
{
	if (udma_seg_is_gpu(seg)) {
#ifdef CONFIG_UMMU_MATT_PHYS_SG
		int ret;

		ret = udma_ioummu_unmap_phys_sg(
			l_tid, r_tid, addr, size,
			ctx->mm);
		if (ret)
			pr_err("UDMA GPU unmap failed ret=%d\n", ret);
#endif
		return;
	}

	udma_ioummu_unmap(l_tid, r_tid, addr, size);
}

static int udma_pin_pages_and_ioummu_map(struct ubcore_device *ub_dev, struct udma_context *ctx,
					 struct udma_segment *seg, struct ubcore_seg_cfg *cfg,
					 uint32_t tid)
{
	uint32_t access = seg->core_tseg.seg.attr.bs.access;
	bool local_only = access & UBCORE_ACCESS_LOCAL_ONLY;
	int prot = IOMMU_WRITE | IOMMU_READ;
	bool dirty = false;
	int ret = 0;

	/*
	 * GPU兼容测试补丁 — 环节 4.2～7（sva_sep_mode 用户态注册主路径）
	 *
	 * GPU: vendor pin (MetaX acquire/get_mem or NVIDIA get_pages)
	 *       → phys SG → matt_map_phys_sg. Never pin_user_pages.
	 */
	if (udma_seg_cfg_is_gpu(cfg)) {
		ret = udma_gpu_pin_seg_pages(to_udma_dev(ub_dev), seg, cfg);
		if (unlikely(ret))
			return ret;

		seg->tid = tid;

		if (!local_only) {
			ret = udma_ioummu_remote_map(tid, ctx, seg, prot);
			if (unlikely(ret)) {
				dev_err(ctx->dev->dev,
					"GPU seg ioummu remote map failed, ret=%d\n", ret);
				goto err_gpu_pin;
			}
		}

		ret = udma_iommu_local_map(ub_dev, ctx, seg, cfg, prot);
		if (unlikely(ret)) {
			dev_err(ctx->dev->dev,
				"GPU seg ioummu local map failed, ret=%d\n", ret);
			goto err_gpu_remote_unmap;
		}

		return 0;

err_gpu_remote_unmap:
		if (!local_only)
			udma_seg_ioummu_unmap(ctx, UMMU_INVALID_TID, tid, seg,
				seg->addr, seg->length);
err_gpu_pin:
		udma_gpu_unpin_seg_pages(seg);
		return ret;
	}

	/* HOST 段: pin_user_pages → SG(struct page) → UMMU（原逻辑） */
	ret = udma_pin_seg_pages(ub_dev, ctx, seg, cfg, &prot);
	if (unlikely(ret))
		return ret;

	if (!local_only) {
		ret = udma_ioummu_remote_map(tid, ctx, seg, prot);
		if (unlikely(ret)) {
			dev_err(ctx->dev->dev, "IOMMU remote map failed, ret = %d.\n", ret);
			goto err_ioummu_remote_map;
		}
	}

	ret = udma_iommu_local_map(ub_dev, ctx, seg, cfg, prot);
	if (unlikely(ret)) {
		dirty = true;
		dev_err(ctx->dev->dev, "IOMMU local map failed, ret = %d.\n", ret);
		goto err_ioummu_local_map;
	}

	return ret;
err_ioummu_local_map:
	if (!local_only)
		udma_seg_ioummu_unmap(
			ctx, UMMU_INVALID_TID, tid, seg,
			seg->addr, PAGE_SIZE * udma_cal_npages(seg->addr, seg->length));
		//udma_ioummu_unmap(UMMU_INVALID_TID, tid, seg->addr,
			//	  PAGE_SIZE * udma_cal_npages(seg->addr, seg->length));
err_ioummu_remote_map:
	udma_unpin_seg_pages(seg, dirty);

	return ret;
}




static void udma_unpin_pages_and_unioummu_map(struct udma_context *ctx, struct udma_segment *seg,
					      uint32_t tid)
{
	uint32_t access = seg->core_tseg.seg.attr.bs.access;
	bool local_only = access & UBCORE_ACCESS_LOCAL_ONLY;
	struct udma_range_list_node *current_node;
	struct udma_range_list pageList = {};

	if (!local_only)
		udma_seg_ioummu_unmap(
			ctx, UMMU_INVALID_TID, tid, seg, seg->addr,
			PAGE_SIZE * udma_cal_npages(seg->addr, seg->length));
		//udma_ioummu_unmap(UMMU_INVALID_TID, tid, seg->addr,
			//	  PAGE_SIZE * udma_cal_npages(seg->addr, seg->length));

	mutex_lock(&ctx->seg_tree->lock);
	udma_seg_range_release(ctx, seg, &pageList);
	current_node = pageList.head;
	while (current_node != NULL) {
		/*
		udma_ioummu_unmap(ctx->tid, UMMU_INVALID_TID, current_node->start,
				  PAGE_SIZE * udma_cal_npages(current_node->start,
				  current_node->length));
		current_node = current_node->next;
		*/
		size_t unmap_size;

		unmap_size = PAGE_SIZE *
			udma_cal_npages(current_node->start,
				current_node->length);

		udma_seg_ioummu_unmap(
			ctx, ctx->tid, UMMU_INVALID_TID, seg,
			current_node->start, unmap_size);

		current_node = current_node->next;
	}
	udma_range_list_destroy(&pageList);
	mutex_unlock(&ctx->seg_tree->lock);

	udma_unpin_seg_pages(seg, true);
}

static size_t udma_seg_unmap_size(const struct udma_segment *seg)
{
	return PAGE_SIZE * udma_cal_npages(seg->addr, seg->length);
}

/*
 * Isolated SVA (sva_sep_mode_en == 0) binds the process mm and walks
 * CPU page tables. CUDA GPU VAs are not backed by the nvidia_p2p BAR
 * PAs in those tables, so a successful get_pages still UMMU-faults
 * (event 0x0a at an address inside the GPU VA). Install a MATT
 * physical-SG overlay at the GPU VA.
 *
 * Do not call udma_iommu_local_map() here: that path uses
 * ctx->seg_tree, which is only allocated when sva_sep_mode_en == 1.
 */
static int udma_gpu_matt_map_isolated(struct udma_context *ctx,
				      struct udma_segment *seg)
{
#ifdef CONFIG_UMMU_MATT_PHYS_SG
	uint32_t access = seg->core_tseg.seg.attr.bs.access;
	bool local_only = access & UBCORE_ACCESS_LOCAL_ONLY;
	int prot = IOMMU_WRITE | IOMMU_READ;
	int ret;

	if (!ctx || !ctx->mm || !seg->umem)
		return -EINVAL;

	if (!local_only) {
		ret = udma_ioummu_remote_map(seg->tid, ctx, seg, prot);
		if (ret)
			return ret;
	}

	ret = udma_ioummu_map_phys_sg(ctx->tid, UMMU_INVALID_TID, prot,
				      seg->addr, &seg->umem->append.sgt,
				      ctx->mm);
	if (ret) {
		if (!local_only)
			udma_seg_ioummu_unmap(ctx, UMMU_INVALID_TID, seg->tid,
					      seg, seg->addr,
					      udma_seg_unmap_size(seg));
		return ret;
	}

	seg->gpu.matt_mapped = true;
	return 0;
#else
	return -EOPNOTSUPP;
#endif
}

static void udma_gpu_matt_unmap_isolated(struct udma_context *ctx,
					 struct udma_segment *seg)
{
	uint32_t access;
	bool local_only;
	size_t size;

	if (!seg->gpu.matt_mapped)
		return;

	access = seg->core_tseg.seg.attr.bs.access;
	local_only = access & UBCORE_ACCESS_LOCAL_ONLY;
	size = udma_seg_unmap_size(seg);

	if (ctx) {
		udma_seg_ioummu_unmap(ctx, ctx->tid, UMMU_INVALID_TID, seg,
				      seg->addr, size);
		if (!local_only)
			udma_seg_ioummu_unmap(ctx, UMMU_INVALID_TID, seg->tid,
					      seg, seg->addr, size);
	}
	seg->gpu.matt_mapped = false;
}

static struct ubcore_target_seg *
udma_register_dmabuf_seg(struct ubcore_device *ub_dev, struct ubcore_seg_cfg *cfg,
			 struct ubcore_udata *udata)
{
#if defined(CONFIG_UMMU_MATT_PHYS_SG) && IS_ENABLED(CONFIG_DMA_SHARED_BUFFER)
	struct udma_register_seg_dmabuf_ucmd command;
	struct udma_context *ctx;
	struct udma_segment *seg;
	int ret;

	static_assert(sizeof(struct udma_register_seg_dmabuf_ucmd) == 16);
	static_assert(offsetof(struct udma_register_seg_dmabuf_ucmd, offset) == 8);

	if (!udata->uctx || !udata->udrv_data->in_addr ||
	    udma_check_seg_cfg(to_udma_dev(ub_dev), cfg) ||
	    cfg->token_id->uctx != udata->uctx)
		return ERR_PTR(-EINVAL);
	if (copy_from_user(&command, u64_to_user_ptr(udata->udrv_data->in_addr),
			   sizeof(command)))
		return ERR_PTR(-EFAULT);
	if (command.legacy_gpu)
		return ERR_PTR(-EINVAL);

	ctx = to_udma_context(udata->uctx);
	seg = kzalloc(sizeof(*seg), GFP_KERNEL);
	if (!seg)
		return ERR_PTR(-ENOMEM);

	udma_init_seg_cfg(seg, cfg);
	seg->tid = to_udma_tid(cfg->token_id)->tid;
	/* Keep a driver reference across failed rollback and the ubcore
	 * pre-decrement in unregister. The user command holds the token
	 * object while this registration is in progress.
	 */
	atomic_inc(&cfg->token_id->use_cnt);
	ret = udma_dmabuf_register(ctx, ub_dev->dma_dev, seg, seg->tid,
				   command.fd, command.offset);
	if (ret) {
		if (!seg->dmabuf) {
			atomic_dec(&cfg->token_id->use_cnt);
			kfree(seg);
		}
		return ERR_PTR(ret);
	}
	seg->dmabuf_registered = true;
	return &seg->core_tseg;
#else
	return ERR_PTR(-EOPNOTSUPP);
#endif
}

struct ubcore_target_seg *udma_register_seg(struct ubcore_device *ub_dev,
					    struct ubcore_seg_cfg *cfg,
					    struct ubcore_udata *udata)
{
	struct udma_dev *udma_dev = to_udma_dev(ub_dev);
	struct udma_tid *udma_tid;
	struct udma_segment *seg;
	struct iommu_sva *ksva;
	int ret = 0;

	/*
	 * GPU兼容测试补丁: GPU 标记从 udata->udrv_data 私有通道读出，打到
	 * 本地 cfg（= ubcore_register_seg 里的 tmp_cfg 局部拷贝）上。此时
	 * ubcore_check_register_seg_para() 已经用未被修改的原始 flag 校验
	 * 通过，这里打哪个 bit 都不会影响校验结果或用户可见的 seg.attr。
	 */
	if (udata && udata->udrv_data &&
	    udata->udrv_data->in_len > sizeof(struct udma_register_seg_ucmd)) {
		if (udata->udrv_data->in_len != sizeof(struct udma_register_seg_dmabuf_ucmd))
			return ERR_PTR(-EINVAL);
		return udma_register_dmabuf_seg(ub_dev, cfg, udata);
	}
	if (udma_seg_ucmd_is_gpu(udata))
		cfg->flag.value |= UBCORE_REG_SEG_GPU_VA;

	ret = udma_check_seg_cfg(udma_dev, cfg);
	if (ret)
		return NULL;

	seg = kzalloc(sizeof(*seg), GFP_KERNEL);
	if (!seg)
		return NULL;

	seg->kernel_mode = udata == NULL;
	udma_init_seg_cfg(seg, cfg);
	udma_tid = to_udma_tid(seg->core_tseg.token_id);

	if (udata && udma_dev->caps.sva_sep_mode_en) {
        dev_info(udma_dev->dev,"MATT START:kernel_mode=%d\n", seg->kernel_mode);
		ret = udma_pin_pages_and_ioummu_map(ub_dev, to_udma_context(udata->uctx), seg,
						    cfg, udma_tid->tid);
		if (ret) {
			dev_err(udma_dev->dev, "IOMMU map failed, ret = %d.\n", ret);
			goto err_pin_seg;
		}
		return &seg->core_tseg;
	}

	if (!cfg->flag.bs.non_pin) {
		/*
		 * Isolated SVA (sva_sep_mode_en == 0): no ctx->seg_tree.
		 * HOST: pin only; UMMU walks the process page tables.
		 * GPU:  pin BAR PAs, then install a MATT phys-SG overlay.
		 *       Do not call udma_pin_pages_and_ioummu_map() here.
		 */
		if (udma_seg_cfg_is_gpu(cfg)) {
			printk("GPU pin pages\n");
			ret = udma_gpu_pin_seg_pages(udma_dev, seg, cfg);
			if (!ret)
				seg->tid = udma_tid->tid;
			if (!ret && udata) {
				ret = udma_gpu_matt_map_isolated(
					to_udma_context(udata->uctx), seg);
				if (ret) {
					dev_err(udma_dev->dev,
						"GPU isolated MATT map failed va=0x%llx len=0x%llx ret=%d\n",
						seg->addr, seg->length, ret);
					udma_gpu_unpin_seg_pages(seg);
				} else {
					dev_info(udma_dev->dev,
						 "GPU isolated MATT map OK va=0x%llx len=0x%llx tid=%u\n",
						 seg->addr, seg->length, seg->tid);
				}
			}
		} else {
			ret = udma_pin_segment(ub_dev, cfg, seg,
					       !!(cfg->flag.bs.access & UBCORE_ACCESS_WRITE));
		}
		if (ret) {
			dev_err(udma_dev->dev, "pin segment failed, ret = %d.\n", ret);
			goto err_pin_seg;
		}
	}

	if (udata) {
		dev_info(udma_dev->dev,
			 "MATT END:kernel_mode=%d gpu=%d sva_sep=%d matt_mapped=%d\n",
			 seg->kernel_mode, udma_seg_is_gpu(seg),
			 udma_dev->caps.sva_sep_mode_en, seg->gpu.matt_mapped);
		return &seg->core_tseg;
	}
		

	mutex_lock(&udma_dev->ksva_mutex);
	ksva = (struct iommu_sva *)xa_load(&udma_dev->ksva_table, udma_tid->tid);
	if (!ksva) {
		dev_err(udma_dev->dev,
			"unable to get ksva while register segment, token maybe is free.\n");
		goto err_load_ksva;
	}
    
	ret = udma_sva_grant(cfg, ksva);
	if (ret) {
		dev_err(udma_dev->dev,
			"ksva grant failed token policy %d, access %d, ret = %d.\n",
			cfg->flag.bs.token_policy, cfg->flag.bs.access, ret);
		goto err_load_ksva;
	}
	mutex_unlock(&udma_dev->ksva_mutex);

	if (dfx_switch)
		udma_dfx_store_seg(udma_dev, cfg);
    dev_info(udma_dev->dev,
			"MAPT END:kernel_mode = %d\n",seg->kernel_mode);
	return &seg->core_tseg;

err_load_ksva:
	mutex_unlock(&udma_dev->ksva_mutex);
	udma_unpin_seg(seg, false);
err_pin_seg:
	seg->token_value = 0;
	kfree(seg);
	return NULL;
}

int udma_unregister_seg(struct ubcore_target_seg *ubcore_seg)
{
	struct udma_tid *udma_tid = to_udma_tid(ubcore_seg->token_id);
	struct udma_dev *udma_dev = to_udma_dev(ubcore_seg->ub_dev);
	struct udma_segment *seg = to_udma_seg(ubcore_seg);
	struct ummu_token_info token_info;
	struct iommu_sva *ksva;
	int ret;

#if defined(CONFIG_UMMU_MATT_PHYS_SG) && IS_ENABLED(CONFIG_DMA_SHARED_BUFFER)
	if (seg->dmabuf) {
		ret = udma_dmabuf_unregister(to_udma_context(ubcore_seg->uctx), seg);
		if (ret) {
			/* ubcore decrements before calling the provider. A failed
			 * explicit destroy keeps the handle for retry.
			 */
			atomic_inc(&ubcore_seg->token_id->use_cnt);
			return ret;
		}
		atomic_dec(&ubcore_seg->token_id->use_cnt);
		kfree(seg);
		return 0;
	}
#endif
	if (!seg->kernel_mode)
		goto common_process;

	mutex_lock(&udma_dev->ksva_mutex);
	ksva = (struct iommu_sva *)xa_load(&udma_dev->ksva_table, udma_tid->tid);
	if (!ksva) {
		dev_warn(udma_dev->dev,
			 "unable to get ksva while unregister segment, token maybe is free.\n");
	} else {
		if (seg->token_value_valid) {
			token_info.tokenVal = seg->token_value;
			ret = iommu_sva_ungrant(ksva,
						     (void *)(uintptr_t)ubcore_seg->seg.ubva.va,
						     ubcore_seg->seg.len, &token_info);
			token_info.tokenVal = 0;
		} else {
			ret = iommu_sva_ungrant(ksva,
						     (void *)(uintptr_t)ubcore_seg->seg.ubva.va,
						     ubcore_seg->seg.len, NULL);
		}
		if (ret) {
			mutex_unlock(&udma_dev->ksva_mutex);
			dev_err(udma_dev->dev, "unregister segment failed, ret = %d.\n", ret);
			return ret;
		}
	}
	mutex_unlock(&udma_dev->ksva_mutex);

	udma_iotlb_sync(udma_dev, seg->addr, seg->length);
	if (dfx_switch)
		udma_dfx_delete_seg(udma_dev, ubcore_seg->token_id->token_id,
				    ubcore_seg->seg.ubva.va);

common_process:
	if (!seg->kernel_mode && udma_dev->caps.sva_sep_mode_en) {
		udma_unpin_pages_and_unioummu_map(to_udma_context(ubcore_seg->uctx),
						  seg, udma_tid->tid);
	} else {
		if (udma_seg_is_gpu(seg) && ubcore_seg->uctx)
			udma_gpu_matt_unmap_isolated(
				to_udma_context(ubcore_seg->uctx), seg);
		udma_unpin_seg(seg, true);
	}
	seg->token_value = 0;
	kfree(seg);

	return 0;
}

struct ubcore_target_seg *udma_import_seg(struct ubcore_device *dev,
					  struct ubcore_target_seg_cfg *cfg,
					  struct ubcore_udata *udata)
{
	struct udma_dev *udma_dev = to_udma_dev(dev);
	struct udma_segment *seg;

	if (cfg->seg.attr.bs.token_policy > UBCORE_TOKEN_PLAIN_TEXT) {
		dev_err(udma_dev->dev, "invalid token policy = %d.\n",
			cfg->seg.attr.bs.token_policy);
		return NULL;
	}

	seg = kzalloc(sizeof(*seg), GFP_KERNEL);
	if (!seg)
		return NULL;

	if (cfg->seg.attr.bs.token_policy != UBCORE_TOKEN_NONE) {
		seg->token_value = cfg->token_value.token;
		seg->token_value_valid = true;
	}

	seg->tid = cfg->seg.token_id >> UDMA_TID_SHIFT;

	return &seg->core_tseg;
}

int udma_unimport_seg(struct ubcore_target_seg *tseg)
{
	struct udma_segment *seg;

	seg = to_udma_seg(tseg);
	seg->token_value = 0;
	kfree(seg);

	return 0;
}

void udma_destroy_seg_tree_table(void)
{
	struct udma_seg_tree *seg_tree = NULL;
	unsigned long tid = 0;

	mutex_lock(&g_seg_tree_mutex);
	if (!xa_empty(&g_seg_tree_table))
		pr_warn("seg_tree_table is not empty.\n");

	xa_for_each(&g_seg_tree_table, tid, seg_tree) {
		__xa_erase(&g_seg_tree_table, tid);
		udma_seg_tree_destroy(seg_tree);
	}
	mutex_unlock(&g_seg_tree_mutex);
	xa_destroy(&g_seg_tree_table);
	mutex_destroy(&g_seg_tree_mutex);
}
