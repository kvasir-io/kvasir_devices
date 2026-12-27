# Serial Wire Debug as a host speaks it (src/kvasir/Swd): the debug port layer and the memory access port against a
# simulated target (SimTarget.hpp) that is the Phy and everything behind it.
kvasir_devices_test(swd_dap_test SOURCE dap_test.cpp)
kvasir_devices_test(swd_mem_ap_test SOURCE mem_ap_test.cpp)
# A Cortex-M behind it (SimCore.hpp): halt, registers, resets, breakpoints, the sampled program counter; the RP2350's
# own access port.
kvasir_devices_test(swd_cortex_m_test SOURCE cortex_m_test.cpp)
# Routines of the target called from the debugger (Call.hpp) and the RP2350's flash written through its boot ROM
# (targets/Rp2350Flash.hpp), against a simulated RP2350 (SimRp2350.hpp).
kvasir_devices_test(swd_rp2350_flash_test SOURCE rp2350_flash_test.cpp)
# The simulated RP2350 itself, pinned to the datasheets before a writer is tested against it: the hash hardware
# (SimHash.hpp: SHA-256 core, the DMA sniffer; the accelerator and DMA channel 0 in SimRp2350.hpp) and the flash side
# (SimFlashPart.hpp: part rows, erase commands; the boot ROM's routines, read modes, XIP cache, boot image search).
kvasir_devices_test(swd_sim_hash_test SOURCE sim_hash_test.cpp)
kvasir_devices_test(swd_sim_flash_part_test SOURCE sim_flash_part_test.cpp)
