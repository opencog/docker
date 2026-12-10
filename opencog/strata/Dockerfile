#
# Container with AtomSpace plus Ollama
#
# Usage:
# 1. docker build -t opencog/ollama .
# 2. docker create --name aol --hostname aol --gpus all \
#        --ulimit memlock=-1:-1 \
#        -p 18082:18082 -p 18083:18083 \
#        -p 11434:11434 -e OLLAMA_HOST=0.0.0.0 \
#        -p 49374:49374 \
#        -v /home/linas/foobar:/home/opencog/foobar \
#        -it opencog/ollama
# 3. docker start -i aol
#
# The --ulimit memlock=-1:-1 allows the PLE tables to be memlocked into
# RAM. This avoids having them get reclaimed under memory pressure.
#
# What are the interesting ports?
# 8080 is where the strata server does its stuff.
# 11434 is where ollama sits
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
COPY --from=ollama /bin/ollama /usr/bin/ollama
COPY --from=ollama /usr/lib/ollama /usr/lib/ollama

# Do everything else as the opencog user.
USER opencog
WORKDIR /home/opencog

COPY --chown=opencog:opencog /scripts/ /home/opencog

# Adjust per your personal setup.
# View GPU ram with `nvidia-smi` or with `nvtop`
#
# Pull several models. Numbers in paren are the capability scores.
#
# General:
#   The `ornith-1.5:397b` (62.47) is a 242GB download, 256K ctxt
#   The `gemma4:31b` (54.39) is a 19GB download, 256K ctxt
#   The `bonsai-2:27b` (53.95) is a 8.3GB download, 256K ctxt
#        Self-identifies as Qwen (Tongyi Qianwen) qwen3.5 based
#        Training date cutoff sometime 2026
#   The `qwen3.6:27b` (48.13) is an 18GB download, 256K ctxt
#   The `granite4.2:8b` (36.78) is a 5.3GB download, 128K ctxt
#   The `gemma4:12b` (35.48) is a 7.7GB download, 256K ctxt
#   The `ornith-1.5:9b` (34.04) is a 6.6GB download, 256K ctxt
#
# Embeddings:
#   The `nomic-embed-text` is small (300 MB), good for embeddings.
#
# Coding on a 16GB VRAM GPU:
#   gpt-oss:20b -- has a 128K ctxt window
#   qwen3-coder:30b -- Won't fit into 16GB VRAM
#
#   deepseek-coder:33b -- not usable with only 16GB VRAM
#   deepseek-coder-v2:lite --  11GB VRAM, Mixture of experts
#        BUT IT HAS NO TOOL CALLS!! and can't be used for coding!
#   qwen2.5-coder:14b -- Q4_K_M about 9GB VRAM
#   qwen2.5-coder:7b
#        BUT neither works well with OpenCode. Try an agent-capable model...
#   codellama:7b
#
# Coding on a 512GB RAM CPU:
#   Qwen3-Coder-Next (80B MoE, ~3B active)
#      qwen3-coder-next
#      qwen3-coder-next:q4_K_M (52 GB, default 4-bit)
#      qwen3-coder-next:q8_0 (85 GB, 8-bit)
#      Training cutoff **October 2024**
#   Qwen3.5-122B-A10B
#      qwen3.5:122b (81 GB, default 4-bit)
#      qwen3.5:122b-q8_0 (8-bit)
#   Qwen3.8-27B
#      qwen3.8:27b or qwen3.8:27b-q4_K_M (18 GB, 4-bit)
#      qwen3.8:27b-q8_0 (30 GB, 8-bit)
#      qwen3.8:27b-bf16 (56 GB, full unquantized 16-bit)
#   Qwen3.8-Flash-Next (125B MoE, 6B active)
#      qwen3.8-flash-next:125b-a6b-q4_K_M (120 GB)
#      qwen3.8-flash-next:125b-a6b-q8_0 (189 GB)
#
#   DeepSeek V4 Flash -- 284B MoE (~13B active)
#      hosted, pull GGUF from huggingface
#      hf.co/bartowski/DeepSeek-V4-Flash-GGUF:MXFP4 (~155 GB)
#      hf.co/unsloth/DeepSeek-V4-Flash-GGUF:UD-Q4_K_XL (~155 GB)
#      hf.co/unsloth/DeepSeek-V4-Flash-GGUF:UD-Q8_K_XL (~162 GB)
#   Motif (314B MoE): A sparse MoE mode (~13B active)
#      hosted, pull GGUF from huggingface
#   MiniMax M3.1 Flash 428B MoE  (~23B active)
#      hosted, pull GGUF from huggingface
#
# Disable for now.
#RUN ollama serve & \
#    PID=$! && \
#    until ollama list > /dev/null 2>&1; do sleep 1; done && \
#    ollama pull nomic-embed-text ; \
#    ollama pull bonsai-2:27b ; \
#    ollama pull qwen2.5-coder:14b ; \
#    kill $PID 2>/dev/null; true

# Don't unload the model (default unload after 5 minutes)
ENV OLLAMA_KEEP_ALIVE=-1

# Expose the ollama port at 11434 and two cogserver ports.
EXPOSE 11434
EXPOSE 18082
EXPOSE 18083

# Run tini as PID1 and bash as PID2. tini will manage signals, etc.
ENTRYPOINT ["/usr/bin/tini", "--"]
CMD ["/bin/bash"]

ONBUILD USER root
