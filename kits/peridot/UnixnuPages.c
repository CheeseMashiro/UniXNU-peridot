/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Native 4 KiB page kernel: stack alignment shift exported for the fileset prelink.
 *
 * kits/XnuPrelink/fixtures/fileset-24A446-d17ap-symbols.json binds AppleMobileFileIntegrity's GOT slot
 * for PAGE_SHIFT_CONST to this symbol instead of the page shift.  AMFI's only reader of that slot is the
 * CoreEntitlements DER iterator stack check
 *
 *     sp & ((1 << *slot) - 1) < 0x80  ->  error 2
 *
 * which assumes the stack base is aligned to 1 << slot, as it is on 16 KiB-page Apple kernels (two guard
 * pages below the stack, 32 KiB alignment).  On the native 4 KiB kernel the stack starts 8 KiB into a
 * 32 KiB-aligned allocation, so a page shift of 14 makes that check reject valid frames at fixed call
 * depths (OSEntitlements copyDictionary failed with 14 on the exec path).  With the allocation shift 15,
 * sp & 0x7fff stays inside [8 KiB, 24 KiB) for every frame while PAGE_SHIFT_CONST keeps its page meaning
 * for all other kexts.
 *
 * This archive is force-loaded into the kernel, so the definition is visible to the prelink matcher as
 * _unixnu_kernel_stack_shift.
 */
int unixnu_kernel_stack_shift = 15;