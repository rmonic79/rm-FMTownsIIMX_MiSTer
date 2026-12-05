derive_pll_clocks
derive_clock_uncertainty

# ============================================================================
# FM Towns II MX — core specific timing constraints
# ============================================================================
# The clocks come from the PLL (rtl/pll/pll.qip).
# ============================================================================

# ============================================================================
# Video on clk_sys with the CRTC dot clock as an ENABLE (tvideo.sv, DOT
# CLOCK): pce is high N clocks out of D = 880000, with N = 378000 / 324000 /
# 332310 / 277893 for CLKSEL 0..3. 2N < D for all four, so pce is never high
# two clocks in a row: every register it gates changes and captures at edges
# at least two clocks apart, and a path between two of them has two periods
# by construction. Without this every dot-paced path is required in one
# period (15 ns): the geometry of videocont, 34 ns of logic that fitted the
# 40 ns dot clock, became the worst path of the core and took the fitter's
# effort away from the CPU (build 19:47: CPU worst -10.9 ns and 9414 failing
# endpoints, against -5.5 ns worst in the build before, which runs).
# Only registers gated by pce/vce are listed, by name. Not listed, and so
# single-cycle as they must be: pce, vidce and dot_acc of tvideo (every
# clock), the SDRAM side of videocont (rclk, every clock: v0pend, state,
# fetchaddr...), the palette read addresses of anapal, the line-buffer ports,
# and everything the video outputs feed (vsint, sprite_engine, the framework
# that samples the picture one clock after it changes).
# ============================================================================
set vce_regs [get_registers {
	*tvideo:vid|hcount* *tvideo:vid|vcount*
	*tvideo:vid|V1DLY0* *tvideo:vid|V2DLY0* *tvideo:vid|V1HPOSZ* *tvideo:vid|V2HPOSZ*
	*tvideo:vid|Zcount0* *tvideo:vid|Zcount1*
	*tvideo:vid|C8SEL0* *tvideo:vid|C4V1SEL* *tvideo:vid|C4V2SEL* *tvideo:vid|C8V1SELD0* *tvideo:vid|C8V2SELD0*
	*tvideo:vid|hcompb* *tvideo:vid|HHCOMP* *tvideo:vid|VCOMP* *tvideo:vid|VSend*
	*tvideo:vid|VVIDEN1d* *tvideo:vid|VVIDEN2d*
	*tvideo:vid|vidVS* *tvideo:vid|vidHS* *tvideo:vid|vidCS* *tvideo:vid|viden*
	*tvideo:vid|hven* *tvideo:vid|vven*
	*videocont:vidc|a_* *videocont:vidc|q_*
	*videocont:vidc|g1_* *videocont:vidc|g2_* *videocont:vidc|g3_* *videocont:vidc|g4_* *videocont:vidc|g5_*
	*videocont:vidc|s_* *videocont:vidc|curH0addr* *videocont:vidc|curH1addr*
	*videocont:vidc|ZHcount0* *videocont:vidc|ZHcount1*
	*videocont:vidc|ramsel0* *videocont:vidc|ramsel1* *videocont:vidc|dsel0* *videocont:vidc|dsel1*
	*videocont:vidc|started* *videocont:vidc|V0read* *videocont:vidc|V1read*
	*videocont:vidc|POFF0* *videocont:vidc|POFF1* *videocont:vidc|ROWMASK0* *videocont:vidc|ROWMASK1*
	*videocont:vidc|wrapmask0* *videocont:vidc|wrapmask1* *videocont:vidc|flen0* *videocont:vidc|flen1*
}]
set_multicycle_path -setup 2 -from $vce_regs -to $vce_regs
set_multicycle_path -hold  1 -from $vce_regs -to $vce_regs
