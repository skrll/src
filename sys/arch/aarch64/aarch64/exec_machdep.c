/* $NetBSD: exec_machdep.c,v 1.10 2021/09/23 15:19:03 ryo Exp $ */

/*-
 * Copyright (c) 2014 The NetBSD Foundation, Inc.
 * All rights reserved.
 *
 * This code is derived from software contributed to The NetBSD Foundation
 * by Matt Thomas of 3am Software Foundry.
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
 * THIS SOFTWARE IS PROVIDED BY THE NETBSD FOUNDATION, INC. AND CONTRIBUTORS
 * ``AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
 * TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL THE FOUNDATION OR CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include <sys/cdefs.h>

__KERNEL_RCSID(1, "$NetBSD: exec_machdep.c,v 1.10 2021/09/23 15:19:03 ryo Exp $");

#include "opt_compat_netbsd.h"
#include "opt_compat_netbsd32.h"

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/proc.h>
#include <sys/exec.h>
#include <sys/cprng.h>

#include <uvm/uvm_extern.h>

#include <compat/common/compat_util.h>
#include <sys/exec_elf.h>			/* mandatory */
#include <sys/cpu.h>

#ifdef COMPAT_NETBSD32
#include <compat/netbsd32/netbsd32_exec.h>
#endif

#include <aarch64/armreg.h>
#include <aarch64/cpu.h>
#include <aarch64/cpufunc.h>
#include <aarch64/frame.h>
#include <aarch64/hwcap.h>
#include <aarch64/machdep.h>

#include <arm/cpufunc.h>

static void
aarch64_cpu_get_hwcap(struct cpu_info *ci, uint64_t hwcaps[3])
{
	const uint64_t isar0 = ci->ci_id.ac_aa64isar0;
	const uint64_t isar1 = ci->ci_id.ac_aa64isar1;
	const uint64_t mmfr2 = ci->ci_id.ac_aa64mmfr2;
	const uint64_t pfr0 = ci->ci_id.ac_aa64pfr0;
	const uint64_t pfr1 = ci->ci_id.ac_aa64pfr1;
	u_int feature;

	hwcaps[0] = 0;
	hwcaps[1] = 0;
	hwcaps[2] = 0;

	feature = __SHIFTOUT(pfr0, ID_AA64PFR0_EL1_FP);
	if (feature == ID_AA64PFR0_EL1_FP_IMPL ||
	    feature == ID_AA64PFR0_EL1_FP_HP)
		hwcaps[0] |= HWCAP_FP;
	if (feature == ID_AA64PFR0_EL1_FP_HP)
		hwcaps[0] |= HWCAP_FPHP;

	feature = __SHIFTOUT(pfr0, ID_AA64PFR0_EL1_ADVSIMD);
	if (feature == ID_AA64PFR0_EL1_ADV_SIMD_IMPL ||
	    feature == ID_AA64PFR0_EL1_ADV_SIMD_HP)
		hwcaps[0] |= HWCAP_ASIMD;
	if (feature == ID_AA64PFR0_EL1_ADV_SIMD_HP)
		hwcaps[0] |= HWCAP_ASIMDHP;

	feature = __SHIFTOUT(isar0, ID_AA64ISAR0_EL1_AES);
	if (feature != ID_AA64ISAR0_EL1_AES_NONE)
		hwcaps[0] |= HWCAP_AES;
	if (feature == ID_AA64ISAR0_EL1_AES_PMUL)
		hwcaps[0] |= HWCAP_PMULL;
	if (__SHIFTOUT(isar0, ID_AA64ISAR0_EL1_SHA1) !=
	    ID_AA64ISAR0_EL1_SHA1_NONE)
		hwcaps[0] |= HWCAP_SHA1;

	feature = __SHIFTOUT(isar0, ID_AA64ISAR0_EL1_SHA2);
	if (feature != ID_AA64ISAR0_EL1_SHA2_NONE)
		hwcaps[0] |= HWCAP_SHA2;
	if (feature == ID_AA64ISAR0_EL1_SHA2_SHA512HSU)
		hwcaps[0] |= HWCAP_SHA512;

	if (__SHIFTOUT(isar0, ID_AA64ISAR0_EL1_CRC32) !=
	    ID_AA64ISAR0_EL1_CRC32_NONE)
		hwcaps[0] |= HWCAP_CRC32;
	if (__SHIFTOUT(isar0, ID_AA64ISAR0_EL1_ATOMIC) ==
	    ID_AA64ISAR0_EL1_ATOMIC_LSE)
		hwcaps[0] |= HWCAP_ATOMICS;
	if (__SHIFTOUT(isar0, ID_AA64ISAR0_EL1_RDM) ==
	    ID_AA64ISAR0_EL1_RDM_SQRDML)
		hwcaps[0] |= HWCAP_ASIMDRDM;
	if (__SHIFTOUT(isar1, ID_AA64ISAR1_EL1_JSCVT) ==
	    ID_AA64ISAR1_EL1_JSCVT_SUPPORTED)
		hwcaps[0] |= HWCAP_JSCVT;
	if (__SHIFTOUT(isar1, ID_AA64ISAR1_EL1_FCMA) ==
	    ID_AA64ISAR1_EL1_FCMA_SUPPORTED)
		hwcaps[0] |= HWCAP_FCMA;

	feature = __SHIFTOUT(isar1, ID_AA64ISAR1_EL1_LRCPC);
	if (feature >= ID_AA64ISAR1_EL1_LRCPC_PR)
		hwcaps[0] |= HWCAP_LRCPC;
	if (feature == ID_AA64ISAR1_EL1_LRCPC_PR_UR)
		hwcaps[0] |= HWCAP_ILRCPC;

	feature = __SHIFTOUT(isar1, ID_AA64ISAR1_EL1_DPB);
	if (feature >= ID_AA64ISAR1_EL1_DPB_CVAP)
		hwcaps[0] |= HWCAP_DCPOP;
	if (feature == ID_AA64ISAR1_EL1_DPB_CVAP_CVADP)
		hwcaps[1] |= HWCAP2_DCPODP;

	if (__SHIFTOUT(isar0, ID_AA64ISAR0_EL1_SHA3) ==
	    ID_AA64ISAR0_EL1_SHA3_EOR3)
		hwcaps[0] |= HWCAP_SHA3;
	if (__SHIFTOUT(isar0, ID_AA64ISAR0_EL1_SM3) ==
	    ID_AA64ISAR0_EL1_SM3_SM3)
		hwcaps[0] |= HWCAP_SM3;
	if (__SHIFTOUT(isar0, ID_AA64ISAR0_EL1_SM4) ==
	    ID_AA64ISAR0_EL1_SM4_SM4)
		hwcaps[0] |= HWCAP_SM4;
	if (__SHIFTOUT(isar0, ID_AA64ISAR0_EL1_DP) ==
	    ID_AA64ISAR0_EL1_DP_UDOT)
		hwcaps[0] |= HWCAP_ASIMDDP;
	if (__SHIFTOUT(isar0, ID_AA64ISAR0_EL1_FHM) ==
	    ID_AA64ISAR0_EL1_FHM_FMLAL)
		hwcaps[0] |= HWCAP_ASIMDFHM;
	if (__SHIFTOUT(pfr0, ID_AA64PFR0_EL1_DIT) ==
	    ID_AA64PFR0_EL1_DIT_IMPL)
		hwcaps[0] |= HWCAP_DIT;
	if (__SHIFTOUT(mmfr2, ID_AA64MMFR2_EL1_AT) ==
	    ID_AA64MMFR2_EL1_AT_16BIT)
		hwcaps[0] |= HWCAP_USCAT;

	feature = __SHIFTOUT(isar0, ID_AA64ISAR0_EL1_TS);
	if (feature >= ID_AA64ISAR0_EL1_TS_CFINV)
		hwcaps[0] |= HWCAP_FLAGM;
	if (feature == ID_AA64ISAR0_EL1_TS_AXFLAG)
		hwcaps[1] |= HWCAP2_FLAGM2;
	if (__SHIFTOUT(pfr1, ID_AA64PFR1_EL1_SSBS) !=
	    ID_AA64PFR1_EL1_SSBS_NONE)
		hwcaps[0] |= HWCAP_SSBS;
	if (__SHIFTOUT(isar1, ID_AA64ISAR1_EL1_SB) ==
	    ID_AA64ISAR1_EL1_SB_SUPPORTED)
		hwcaps[0] |= HWCAP_SB;

	if (__SHIFTOUT(isar1, ID_AA64ISAR1_EL1_FRINTTS) ==
	    ID_AA64ISAR1_EL1_FRINTTS_SUPPORTED)
		hwcaps[1] |= HWCAP2_FRINT;
	if (__SHIFTOUT(isar1, ID_AA64ISAR1_EL1_I8MM) ==
	    ID_AA64ISAR1_EL1_I8MM_SUPPORTED)
		hwcaps[1] |= HWCAP2_I8MM;
	if (__SHIFTOUT(isar1, ID_AA64ISAR1_EL1_BF16) ==
	    ID_AA64ISAR1_EL1_BF16_BFDOT)
		hwcaps[1] |= HWCAP2_BF16;
	if (__SHIFTOUT(isar1, ID_AA64ISAR1_EL1_DGH) ==
	    ID_AA64ISAR1_EL1_DGH_SUPPORTED)
		hwcaps[1] |= HWCAP2_DGH;
	if (__SHIFTOUT(isar0, ID_AA64ISAR0_EL1_RNDR) ==
	    ID_AA64ISAR0_EL1_RNDR_RNDRRS)
		hwcaps[1] |= HWCAP2_RNG;
#ifdef ARMV85_BTI
	if (aarch64_bti_enabled &&
	    __SHIFTOUT(pfr1, ID_AA64PFR1_EL1_BT) ==
	    ID_AA64PFR1_EL1_BT_SUPPORTED)
		hwcaps[1] |= HWCAP2_BTI;
#endif
#ifdef ARMV83_PAC
	if (aarch64_pac_enabled) {
		if (__SHIFTOUT(isar1, ID_AA64ISAR1_EL1_APA) !=
		    ID_AA64ISAR1_EL1_APA_NONE ||
		    __SHIFTOUT(isar1, ID_AA64ISAR1_EL1_API) !=
		    ID_AA64ISAR1_EL1_API_NONE)
			hwcaps[0] |= HWCAP_PACA;
		if (__SHIFTOUT(isar1, ID_AA64ISAR1_EL1_GPA) !=
		    ID_AA64ISAR1_EL1_GPA_NONE ||
		    __SHIFTOUT(isar1, ID_AA64ISAR1_EL1_GPI) !=
		    ID_AA64ISAR1_EL1_GPI_NONE)
			hwcaps[0] |= HWCAP_PACG;
	}
#endif
}

void
aarch64_get_hwcap(uint64_t hwcaps[3])
{
	struct cpu_info *ci;
	CPU_INFO_ITERATOR cii;
	bool first = true;
	uint64_t cpu_hwcaps[3];

	for (CPU_INFO_FOREACH(cii, ci)) {
		aarch64_cpu_get_hwcap(ci, cpu_hwcaps);
		if (first) {
			memcpy(hwcaps, cpu_hwcaps, sizeof(cpu_hwcaps));
			first = false;
		} else {
			for (u_int i = 0; i < __arraycount(cpu_hwcaps); i++)
				hwcaps[i] &= cpu_hwcaps[i];
		}
	}
	if (first)
		memset(hwcaps, 0, sizeof(cpu_hwcaps));
}

#if EXEC_ELF64
int
aarch64_netbsd_elf64_probe(struct lwp *l, struct exec_package *epp, void *eh0,
	char *itp, vaddr_t *start_p)
{
	return 0;
}

int
aarch64_netbsd_elf64_populate_auxv(struct lwp *l, void *a, size_t len)
{
	AuxInfo **ap = a;
	uint64_t hwcaps = 0;

	/* whatever is added here + 1 */
	if (len < 2)
		return E2BIG;

//	aarch64_get_hwcap1(&hwcaps);
	(*ap)->a_type = AT_HWCAP;
	(*ap)->a_v = hwcaps;
	(*ap)++;
#if 0
	(*ap)->a_type = AT_HWCAP2;
	(*ap)->a_v = hwcaps[1];
	(*ap)++;
	(*ap)->a_type = AT_HWCAP3;
	(*ap)->a_v = hwcaps[2];
	(*ap)++;
#endif

	return 0;
}
#endif

#if EXEC_ELF32
int
aarch64_netbsd_elf32_probe(struct lwp *l, struct exec_package *epp, void *eh0,
	char *itp, vaddr_t *start_p)
{
	const Elf32_Ehdr * const eh = eh0;
	const bool elf_aapcs_p =
	    (eh->e_flags & EF_ARM_EABIMASK) >= EF_ARM_EABI_VER4;

	/* OABI not support */
	if (!elf_aapcs_p)
		return ENOEXEC;
#ifdef __AARCH64EB__
	/* BE32 not support */
	if ((eh->e_flags & EF_ARM_BE8) == 0)
		return ENOEXEC;
#endif

	/*
	 * require aarch32 feature.
	 * XXX should consider some cluster may have no aarch32?
	 */
	if (__SHIFTOUT(l->l_cpu->ci_id.ac_aa64pfr0, ID_AA64PFR0_EL1_EL0) !=
	    ID_AA64PFR0_EL1_EL0_64_32)
		return ENOEXEC;

	/*
	 * Copy (if any) the machine_arch of the executable to the proc.
	 */
	CTASSERT(sizeof(l->l_proc->p_md.md_march32) ==
	    sizeof(epp->ep_machine_arch));
	if (epp->ep_machine_arch[0] != 0)
		strlcpy(l->l_proc->p_md.md_march32, epp->ep_machine_arch,
		    sizeof(l->l_proc->p_md.md_march32));

	return 0;
}
#endif

void
aarch64_setregs_ptrauth(struct lwp *l, bool randomize)
{
#ifdef ARMV83_PAC
	if (!aarch64_pac_enabled)
		return;

	if (randomize) {
		cprng_strong(kern_cprng, l->l_md.md_ia_user,
		    sizeof(l->l_md.md_ia_user), 0);
		cprng_strong(kern_cprng, l->l_md.md_ib_user,
		    sizeof(l->l_md.md_ib_user), 0);
		cprng_strong(kern_cprng, l->l_md.md_da_user,
		    sizeof(l->l_md.md_da_user), 0);
		cprng_strong(kern_cprng, l->l_md.md_db_user,
		    sizeof(l->l_md.md_db_user), 0);
		cprng_strong(kern_cprng, l->l_md.md_ga_user,
		    sizeof(l->l_md.md_ga_user), 0);
	} else {
		memset(l->l_md.md_ia_user, 0,
		    sizeof(l->l_md.md_ia_user));
		memset(l->l_md.md_ib_user, 0,
		    sizeof(l->l_md.md_ib_user));
		memset(l->l_md.md_da_user, 0,
		    sizeof(l->l_md.md_da_user));
		memset(l->l_md.md_db_user, 0,
		    sizeof(l->l_md.md_db_user));
		memset(l->l_md.md_ga_user, 0,
		    sizeof(l->l_md.md_ga_user));
	}
#endif
}

void
setregs(struct lwp *l, struct exec_package *pack, vaddr_t stack)
{
	struct proc * const p = l->l_proc;
	struct trapframe * const tf = lwp_trapframe(l);

	aarch64_setregs_ptrauth(l, true);

	p->p_flag &= ~PK_32;

	/*
	 * void __start(void (*cleanup)(void), const Obj_Entry *obj,
	 *    struct ps_strings *ps_strings);
	 */
	memset(tf, 0, sizeof(*tf));
	tf->tf_reg[2] = p->p_psstrp;
	tf->tf_pc = pack->ep_entry;
	tf->tf_sp = stack & -16L;
	tf->tf_spsr = SPSR_M_EL0T;
}
