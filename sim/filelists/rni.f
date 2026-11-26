// RN-I environment (top: TB_rni): the RTL RN-I(s) next to the RTL RN-F dcache
// and a behavioural rnf_model on the HN-F RTL (through the XP), behavioural SN-F.
-f filelists/rtl.f
../RN-F/RTL/rnf_pkg.sv
../RN-F/RTL/rnf_link.sv
../RN-F/RTL/rnf_tag_ram.sv
../RN-F/RTL/rnf_data_ram.sv
../RN-F/RTL/rnf_dcache.sv
../RN-I/RTL/rni.sv
../common/TB/chi_tb_pkg.sv
../common/TB/rnf_model.sv
../common/TB/snf_model.sv
../RN-F/TB/rnf_tb_pkg.sv
../RN-F/TB/rnf_core_driver.sv
../RN-F/TB/rnf_chi_checker.sv
../RN-I/TB/rni_driver.sv
../RN-I/TB/rni_chi_checker.sv
../RN-I/TB/TB_rni.sv
// TSHR deadlock monitor, bound into every TSHR instance.
../common/TB/tshr_deadlock_mon.sv
