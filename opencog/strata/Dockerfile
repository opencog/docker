#
# Container with Strata.
#
# Based on Ubuntu 26.04; there is no AtomSpace here. This is the
# engine-only container: the strata server lives here, and coding
# clients (e.g. the opencode container) connect to it over the
# network. Strata carries its own Python runtime, so no dev stack
# is needed here.
#
# Usage:
# 1. docker build -t opencog/strata .
# 2. docker create --name astra --hostname astra --gpus all \
#        --ulimit memlock=-1:-1 --cap-add=IPC_LOCK \
#        -p 8080:8080 \
#        -v /home/linas/foobar:/home/opencog/foobar \
#        -it opencog/strata
# 3. docker start -i astra
#
# The --ulimit memlock=-1:-1 allows the PLE tables to be memlocked into
# RAM. This avoids having them get reclaimed under memory pressure.
#
# What are the interesting ports?
# 8080 is where the strata server does its stuff.
#
ARG BASE_OS=ubuntu:26.04
FROM ${BASE_OS}

ENV LAST_APT_UPDATE=2026-12-29
RUN apt-get -y update
RUN apt-get -y upgrade

# tini for PID1 signal handling; sudo for the opencog user; tmux and
# byobu for run-tmux.sh; vim for convenience. curl and ca-certificates
# fetch the strata release below. Strata carries its own Python, so
# no interpreter is needed here.
RUN apt-get -y install sudo tini tmux byobu vim curl ca-certificates

# nvtop is a handy GPU top utility.
RUN apt-get -y --ignore-missing install nvtop

# Install strata. A bit hackalicious, but so what.
ARG STRATA_TAG=v0.2.46
ARG V=0.1.98
RUN curl -L -o /tmp/st.tar.gz https://github.com/Niko1221/Strata/releases/download/${STRATA_TAG}/strata-control-${V}-linux-x86_64.tar.gz
RUN mkdir /opt/strata-control-${V}
RUN tar xzf /tmp/st.tar.gz -C /opt/strata-control-${V} && rm /tmp/st.tar.gz
ENV PATH="/opt/strata-control-${V}/bin:${PATH}"
RUN strata update
RUN strata --version

# Create the opencog user, as in the other containers. The user is
# privileged with no password required.
RUN useradd --create-home --comment "OpenCog Developer" opencog
RUN usermod -a -G sudo opencog
RUN echo '%sudo ALL=(ALL) NOPASSWD:ALL' >> /etc/sudoers

# video provides access to any GPU's on this device.
RUN usermod -a -G video opencog

# The `strata monitor` needs UTF-8 glyphs to display sparklines.
ENV LANG=C.UTF-8
ENV LC_ALL=C.UTF-8

# Do everything else as the opencog user.
USER opencog
WORKDIR /home/opencog

COPY --chown=opencog:opencog /scripts/ /home/opencog

# Adjust per your personal setup.
# View GPU ram with `nvidia-smi` or with `nvtop`
#
# Launch the server, e.g.:
#   strata launch --model GSQ-RCO-IQ3_S --family qwen4-35b-a3b --context 512k \
#     --tune skip --access local --port 8080 --drafting dflash2
# `strata launch` fetches the engine and the model you choose; check
# free memory first (`free -g`). `strata doctor` gives a read-only
# component inventory; `strata --version` reports the version and the
# interpreter it runs on.

# Expose the strata port.
EXPOSE 8080

# Run tini as PID1 and bash as PID2. tini will manage signals, etc.
ENTRYPOINT ["/usr/bin/tini", "--"]
CMD ["/bin/bash"]

ONBUILD USER root
