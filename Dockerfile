# Replication image for "Formal Specification and Control Synthesis of Autonomous
# Robots Using Rulebooks" (T-RO 2026). CPU only.
#   docker build -t osrr/tichakornw__planning:demo .
#   docker run --init --rm -v "$PWD/out:/out" osrr/tichakornw__planning:demo
# /out must be writable by uid 1001 (or add --user "$(id -u):$(id -g)").
FROM ubuntu:22.04
ENV DEBIAN_FRONTEND=noninteractive
# README requirements, plus the LaTeX packages that matplotlib's usetex needs
RUN apt-get update && apt-get install -y --no-install-recommends \
      cmake build-essential python3-matplotlib python3-numpy \
      texlive-latex-base texlive-latex-extra texlive-fonts-recommended cm-super dvipng \
 && rm -rf /var/lib/apt/lists/*
WORKDIR /opt/planning
COPY . .
RUN make all \
 && g++ -std=c++20 -g -Iinclude docker/oracle_dump.cpp build/libcore_lib.a -o build/oracle_dump \
 && chmod +x docker/run_demo.sh && mkdir -p /out && chmod -R a+rwX results /out
RUN useradd -u 1001 -m demo && chown demo /out
USER demo
ENV MPLBACKEND=Agg OUT_DIR=/out MPLCONFIGDIR=/tmp/mpl
CMD ["/opt/planning/docker/run_demo.sh"]
