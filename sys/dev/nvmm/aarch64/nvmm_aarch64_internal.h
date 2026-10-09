/*	$NetBSD$	*/

/*-
 * Copyright (c) 202e Ryo Shimizu <ryo@nerv.org>
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS
 * OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT,
 * INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
 * IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef _NVMM_AARCH64_INTERNAL_H_
#define _NVMM_AARCH64_INTERNAL_H_

#include <aarch64/machdep.h>

static inline struct cpu_info *
aarch64nvmm_curcpu(void)
{
	return (struct cpu_info *)reg_tpidr_el2_read();
}

static inline u_int
aarch64nvmm_cpu_number(void)
{
	return aarch64nvmm_curcpu()->ci_index;
}

/*
 * CPU data for AArch64 NVMM.
 *
 * This structure is used to store the state of the virtual CPU (VCPU) and
 * the exit information when a VM exit occurs.
 */
struct aarch64_cpudata {
	union {
		uint64_t cpudata_pa;		// Only used when e2h_enabled is false.
		uint64_t vbar_el2;		// Only used when e2h_enabled is true
	};
	uint64_t vttbr_el2;
	uint64_t send_event_type;
	bool evt_pending;

	struct nvmm_aarch64_exit exit;
	struct nvmm_aarch64_state host;
	struct nvmm_aarch64_state guest;
};

/*
 * nvmm_aarch64_state contains the guest's view of the ID registers
 * which doesn't need to be context switched. Re-use this area for
 * any host state.
 *
 * Maybe cpudata_pa and vttbr_el2, etc can move here.
 */
struct aarch64_cpudata_hyp {
	uint64_t hcr_el2;
	uint64_t mdcr_el2;
	uint64_t host_cntvoff_el2;
	uint64_t guest_cntvoff_el2;
	uint64_t guest_last_exit_time;
	uint64_t vtimer_fired : 1;
	uint64_t enabled_pmu : 1;
	uint64_t guest_last_time_valid : 1;
	uint64_t reserved : 61;
	/*
	 * Shadow registers for guest visible state.
	 */
};

CTASSERT(sizeof(struct aarch64_cpudata_hyp) <=
    sizeof(struct nvmm_aarch64_state) - offsetof(struct nvmm_aarch64_state, tids));

static inline struct aarch64_cpudata_hyp *
aarch64nvmm_hyp_cpudata(struct aarch64_cpudata *cpudata)
{
	return (struct aarch64_cpudata_hyp *)&cpudata->host.tids;
}

struct nvmm_aarch64_el2_init {
	paddr_t		ni_cpuinfo;
	paddr_t		ni_ttbr0_el2;
	uint64_t	ni_vtcr_el2;
};

char *uartputs(const char *);
int uartprintf(const char * restrict, ...) __printflike(1, 2);

paddr_t aarch64_gva_to_pa(uint64_t, vaddr_t);
paddr_t aarch64_gva_to_ipa(uint64_t, vaddr_t);
paddr_t aarch64_get_fault_ipa(struct trapframe *);

u_int nvmm_aarch64_vmid(void *);

static inline paddr_t
ipa_hpfar_far(vaddr_t hpfar, vaddr_t far)
{
	uint64_t fipa = __SHIFTOUT(hpfar, HPFAR_EL2_FIPA);

	CTASSERT((HPFAR_EL2_FIPA_BITS & PAGE_MASK) == 0);
	return __SHIFTIN(fipa, HPFAR_EL2_FIPA_BITS) | (far & PAGE_MASK);
}

void dump_el2_trapframe(struct trapframe *);

void aarch64_e2h_vmenter(struct aarch64_cpudata *);
void aarch64_hvc_vmenter(paddr_t);

void aarch64_el2_init(struct trapframe *);
void aarch64_el2_vmenter(struct trapframe *);
void aarch64_el2_vmenter_context(struct trapframe *, struct aarch64_cpudata *);
void aarch64_el2_vmexit_trap(struct trapframe *);
void aarch64_el2_vmexit_irq(struct trapframe *);
void aarch64_el2_maintain_ipa(struct trapframe *);

void nvmm_aarch64_load_fpregs(const union fpelem *);
void nvmm_aarch64_save_fpregs(union fpelem *);

extern int aarch64_el2_initted;
extern int nvmm_uartdebug;

#define NVMM_EL2_HVC_INIT		0x0000
#define NVMM_EL2_HVC_VMENTER		0x0001
#define NVMM_EL2_HVC_MAINTAIN_IPA	0x0100

void nvmm_aarch64_maintain_ipa(void *, uint64_t, uint64_t, uint64_t);
#define NVMM_AARCH64_MAINTAIN_OP_TLBI		__BIT(0)	/* none */
#define NVMM_AARCH64_MAINTAIN_OP_TLBI_ALL	__BIT(1)	/* ipa */
#define NVMM_AARCH64_MAINTAIN_OP_ICACHE_SYNC	__BIT(2)	/* va */


#endif /* _NVMM_AARCH64_INTERNAL_H_ */
