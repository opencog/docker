#
# Container with AtomSpace plus Strata
#
# Usage:
# 1. docker build -t opencog/strata .
# 2. docker create --name astra --hostname astra --gpus all \
#        --ulimit memlock=-1:-1 --cap-add=IPC_LOCK \
#        -p 18082:18082 -p 18083:18083 \
#        -p 49374:49374 \
#        -v /home/linas/foobar:/home/opencog/foobar \
#        -it opencog/strata
# 3. docker start -i astra
#
# The --ulimit memlock=-1:-1 allows the PLE tables to be memlocked into
# RAM. This avoids having them get reclaimed under memory pressure.
#
# What are the interesting ports?
# 8080 is where the strata server does its stuff.
# 49374 the opencode default port
#
ARG OS_VERSION=latest
ARG BASE_IMAGE=opencog/atomspace:${OS_VERSION}

# Instead of trying to install ollama, grab a copy of the latest
# docker build of the ollama image, and copy the binaries and
# libs from that.
FROM ollama/ollama:latest AS ollama

FROM ${BASE_IMAGE}

ENV LAST_APT_UPDATE=2026-12-06
RUN apt-get -y update
RUN apt-get -y upgrade

# nvtop is a handy GPU top utility.
RUN apt-get -y --ignore-missing install nvtop

# Opencode stores sessions in sqlite3. Having the CLI is handy for
# introspection.
RUN apt-get -y --ignore-missing install sqlite3

# Copy ollama binary and libs from official ollama docker image.
ENV LAST_OLLAMA_UPDATE=2026-12-06

# Do everything else as the opencog user.
USER opencog
WORKDIR /home/opencog

COPY --chown=opencog:opencog /scripts/ /home/opencog

# Adjust per your personal setup.
# View GPU ram with `nvidia-smi` or with `nvtop`
#

# Expose the opencode port at 49374 and two cogserver ports.
EXPOSE 49374
EXPOSE 18082
EXPOSE 18083

# Run tini as PID1 and bash as PID2. tini will manage signals, etc.
ENTRYPOINT ["/usr/bin/tini", "--"]
CMD ["/bin/bash"]

ONBUILD USER root
