# AirHunt 本机容器化离线基线镜像（bootstrap 壳）。
# 上游仓库没有任何 Docker 支持（官方链路：Ubuntu 24.04 原生 + RoboStack micromamba）。
# 本镜像只提供干净的 Linux 运行壳；conda 环境按 bind-mount 落在宿主机目录，
# 不打进镜像（docker_data.vhdx 只增不缩，环境须可整体删除回收）。
FROM ubuntu:24.04

RUN apt-get update \
 && apt-get install -y --no-install-recommends ca-certificates curl bzip2 git \
 && rm -rf /var/lib/apt/lists/*

# micromamba：消费上游 environment.yml 的同一入口（scripts/env.sh 即 micromamba run）
RUN curl -Ls https://micro.mamba.pm/api/micromamba/linux-64/latest | tar -xj -C /tmp \
 && mv /tmp/bin/micromamba /usr/local/bin/micromamba \
 && micromamba --version

ENV MAMBA_ROOT_PREFIX=/work/mamba-root

WORKDIR /work
# 约定挂载：/mnt/airhunt-src(RO) /mnt/baseline(RO) /work(RW)
ENTRYPOINT ["/bin/bash", "/mnt/baseline/baseline.sh"]
