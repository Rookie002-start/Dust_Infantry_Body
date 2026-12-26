# PRBS-ISID upstream

This directory vendors the three-stage PRBS system-identification core from
[`LYHrmer/gimbal-lqr-eso`](https://github.com/LYHrmer/gimbal-lqr-eso) at commit
`d056b38b1ba081f670e4613a33d6e598510e2b24`.

The sources are copied without algorithm changes. Local build integration and
the hardware bench adapter live outside this directory.

Do not enable the bench in competition firmware. The production configuration
keeps `CONFIG_TRD_GIMBAL_ID_BENCH=n`.
