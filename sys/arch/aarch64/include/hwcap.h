/*	$NetBSD$	*/

/*-
 * Copyright (c) 2026 The NetBSD Foundation, Inc.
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

#ifndef _AARCH64_HWCAP_H_
#define _AARCH64_HWCAP_H_

/* AT_HWCAP */
#define HWCAP_FP		__BIT(0)
#define HWCAP_ASIMD		__BIT(1)
#define HWCAP_EVTSTRM		__BIT(2)
#define HWCAP_AES		__BIT(3)
#define HWCAP_PMULL		__BIT(4)
#define HWCAP_SHA1		__BIT(5)
#define HWCAP_SHA2		__BIT(6)
#define HWCAP_CRC32		__BIT(7)
#define HWCAP_ATOMICS		__BIT(8)
#define HWCAP_FPHP		__BIT(9)
#define HWCAP_ASIMDHP		__BIT(10)
#define HWCAP_CPUID		__BIT(11)
#define HWCAP_ASIMDRDM		__BIT(12)
#define HWCAP_JSCVT		__BIT(13)
#define HWCAP_FCMA		__BIT(14)
#define HWCAP_LRCPC		__BIT(15)
#define HWCAP_DCPOP		__BIT(16)
#define HWCAP_SHA3		__BIT(17)
#define HWCAP_SM3		__BIT(18)
#define HWCAP_SM4		__BIT(19)
#define HWCAP_ASIMDDP		__BIT(20)
#define HWCAP_SHA512		__BIT(21)
#define HWCAP_SVE		__BIT(22)
#define HWCAP_ASIMDFHM		__BIT(23)
#define HWCAP_DIT		__BIT(24)
#define HWCAP_USCAT		__BIT(25)
#define HWCAP_ILRCPC		__BIT(26)
#define HWCAP_FLAGM		__BIT(27)
#define HWCAP_SSBS		__BIT(28)
#define HWCAP_SB		__BIT(29)
#define HWCAP_PACA		__BIT(30)
#define HWCAP_PACG		__BIT(31)
#define HWCAP_GCS		__BIT(32)
#define HWCAP_CMPBR		__BIT(33)
#define HWCAP_FPRCVT		__BIT(34)
#define HWCAP_F8MM8		__BIT(35)
#define HWCAP_F8MM4		__BIT(36)
#define HWCAP_SVE_F16MM		__BIT(37)
#define HWCAP_SVE_ELTPERM	__BIT(38)
#define HWCAP_SVE_AES2		__BIT(39)
#define HWCAP_SVE_BFSCALE	__BIT(40)
#define HWCAP_SVE2P2		__BIT(41)
#define HWCAP_SME2P2		__BIT(42)
#define HWCAP_SME_SBITPERM	__BIT(43)
#define HWCAP_SME_AES		__BIT(44)
#define HWCAP_SME_SFEXPA	__BIT(45)
#define HWCAP_SME_STMOP		__BIT(46)
#define HWCAP_SME_SMOP4		__BIT(47)

/* AT_HWCAP2 */
#define HWCAP2_DCPODP		__BIT(0)
#define HWCAP2_SVE2		__BIT(1)
#define HWCAP2_SVEAES		__BIT(2)
#define HWCAP2_SVEPMULL		__BIT(3)
#define HWCAP2_SVEBITPERM	__BIT(4)
#define HWCAP2_SVESHA3		__BIT(5)
#define HWCAP2_SVESM4		__BIT(6)
#define HWCAP2_FLAGM2		__BIT(7)
#define HWCAP2_FRINT		__BIT(8)
#define HWCAP2_SVEI8MM		__BIT(9)
#define HWCAP2_SVEF32MM		__BIT(10)
#define HWCAP2_SVEF64MM		__BIT(11)
#define HWCAP2_SVEBF16		__BIT(12)
#define HWCAP2_I8MM		__BIT(13)
#define HWCAP2_BF16		__BIT(14)
#define HWCAP2_DGH		__BIT(15)
#define HWCAP2_RNG		__BIT(16)
#define HWCAP2_BTI		__BIT(17)
#define HWCAP2_MTE		__BIT(18)
#define HWCAP2_ECV		__BIT(19)
#define HWCAP2_AFP		__BIT(20)
#define HWCAP2_RPRES		__BIT(21)
#define HWCAP2_MTE3		__BIT(22)
#define HWCAP2_SME		__BIT(23)
#define HWCAP2_SME_I16I64	__BIT(24)
#define HWCAP2_SME_F64F64	__BIT(25)
#define HWCAP2_SME_I8I32	__BIT(26)
#define HWCAP2_SME_F16F32	__BIT(27)
#define HWCAP2_SME_B16F32	__BIT(28)
#define HWCAP2_SME_F32F32	__BIT(29)
#define HWCAP2_SME_FA64		__BIT(30)
#define HWCAP2_WFXT		__BIT(31)
#define HWCAP2_EBF16		__BIT(32)
#define HWCAP2_SVE_EBF16	__BIT(33)
#define HWCAP2_CSSC		__BIT(34)
#define HWCAP2_RPRFM		__BIT(35)
#define HWCAP2_SVE2P1		__BIT(36)
#define HWCAP2_SME2		__BIT(37)
#define HWCAP2_SME2P1		__BIT(38)
#define HWCAP2_SME_I16I32	__BIT(39)
#define HWCAP2_SME_BI32I32	__BIT(40)
#define HWCAP2_SME_B16B16	__BIT(41)
#define HWCAP2_SME_F16F16	__BIT(42)
#define HWCAP2_MOPS		__BIT(43)
#define HWCAP2_HBC		__BIT(44)
#define HWCAP2_SVE_B16B16	__BIT(45)
#define HWCAP2_LRCPC3		__BIT(46)
#define HWCAP2_LSE128		__BIT(47)
#define HWCAP2_FPMR		__BIT(48)
#define HWCAP2_LUT		__BIT(49)
#define HWCAP2_FAMINMAX		__BIT(50)
#define HWCAP2_F8CVT		__BIT(51)
#define HWCAP2_F8FMA		__BIT(52)
#define HWCAP2_F8DP4		__BIT(53)
#define HWCAP2_F8DP2		__BIT(54)
#define HWCAP2_F8E4M3		__BIT(55)
#define HWCAP2_F8E5M2		__BIT(56)
#define HWCAP2_SME_LUTV2	__BIT(57)
#define HWCAP2_SME_F8F16	__BIT(58)
#define HWCAP2_SME_F8F32	__BIT(59)
#define HWCAP2_SME_SF8FMA	__BIT(60)
#define HWCAP2_SME_SF8DP4	__BIT(61)
#define HWCAP2_SME_SF8DP2	__BIT(62)
#define HWCAP2_POE		__BIT(63)

/* AT_HWCAP3 */
#define HWCAP3_MTE_FAR		__BIT(0)
#define HWCAP3_MTE_STORE_ONLY	__BIT(1)
#define HWCAP3_LSFE		__BIT(2)
#define HWCAP3_LS64		__BIT(3)
#define HWCAP3_SVE_B16MM	__BIT(4)
#define HWCAP3_SVE2P3		__BIT(5)
#define HWCAP3_SME_LUT6		__BIT(6)
#define HWCAP3_SME2P3		__BIT(7)
#define HWCAP3_F16MM		__BIT(8)
#define HWCAP3_F16F32DOT	__BIT(9)
#define HWCAP3_F16F32MM		__BIT(10)
#define HWCAP3_SVE_LUT6		__BIT(11)

#endif /* _AARCH64_HWCAP_H_ */
