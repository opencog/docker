#
# Container with AtomSpace plus Opencode
#
# Usage:
# 1. docker build -t opencog/opencode .
# 2. docker create --name aoc --hostname aoc \
#        -p 18082:18082 -p 18083:18083 \
#        -p 49374:49374 \
#        -v /home/linas/foobar:/home/opencog/foobar \
#        -it opencog/opencode
# 3. docker start -i aoc
#
# What are the interesting ports?
# 49374 the opencode default port
# 18082 and 18083 the cogserver ports
#
ARG OS_VERSION=latest
ARG BASE_IMAGE=opencog/atomspace:${OS_VERSION}

FROM ${BASE_IMAGE}

ENV LAST_APT_UPDATE=2026-12-29
RUN apt-get -y update
RUN apt-get -y upgrade

# Opencode stores sessions in sqlite3. Having the CLI is handy for
# introspection.
RUN apt-get -y --ignore-missing install sqlite3

# Do everything else as the opencog user.
USER opencog
WORKDIR /home/opencog

# --- opencode (single binary + wrapper) ---
RUN curl -fsSL https://opencode.ai/v2/install | bash
ENV PATH="/home/opencog/.opencode/bin:${PATH}"

# Session files are normally deleted once they get old enough.
# Disabling prune will keep them from the dawn of time.
ENV OPENCODE_DISABLE_PRUNE=1

# Sanity check
RUN opencode --version

COPY --chown=opencog:opencog /scripts/ /home/opencog

# Expose the opencode port and two cogserver ports.
EXPOSE 49374
EXPOSE 18082
EXPOSE 18083

# Run tini as PID1 and bash as PID2. tini will manage signals, etc.
ENTRYPOINT ["/usr/bin/tini", "--"]
CMD ["/bin/bash"]

ONBUILD USER root
