# Vendored third-party core: PicoRV32

`picorv32.v` is an unmodified copy of the PicoRV32 RV32I core from
<https://github.com/YosysHQ/picorv32> at commit
`ef203c2b0a3fb793280f5114941416c425c5b461`, used under the ISC license
(see `LICENSE` in this directory; the copyright notice is also in the
file header).

OMI uses the `picorv32_axi` wrapper module contained in the same file,
which presents an AXI4-Lite master port — exactly the bus implemented by
`rtl/phase1/omi_axi_lite_interconnect.v`.

Do not edit the vendored file in place; upgrade by re-copying upstream
and noting the new commit here.
