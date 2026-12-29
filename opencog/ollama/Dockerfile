#
# Container with Ollama.
#
# Based directly on the official ollama image; there is no AtomSpace
# here.
#
# Usage:
# 1. docker build -t opencog/ollama .
# 2. docker create --name aol --hostname aol --gpus all \
#        -p 11434:11434 \
#        -v /home/linas/foobar:/home/opencog/foobar \
#        -it opencog/ollama
# 3. docker start -i aol
#
# What are the interesting ports?
# 11434 is where ollama sits
#
# Caution: no authentication on the port 11434 so anyone can touch it.
#
# OLLAMA_HOST is inherited from the official image, which already
# binds to 0.0.0.0:11434.
#
ARG OLLAMA_VERSION=latest
FROM ollama/ollama:${OLLAMA_VERSION}

ENV LAST_APT_UPDATE=2026-12-29
RUN apt-get -y update
RUN apt-get -y upgrade

# tini for PID1 signal handling; sudo for the opencog user; tmux and
# byobu for run-tmux.sh; vim for convenience.
RUN apt-get -y install sudo tini tmux byobu vim

# nvtop is a handy GPU top utility.
RUN apt-get -y --ignore-missing install nvtop

# Create the opencog user, as in the other containers. The user is
# privileged with no password required.
RUN useradd --create-home --comment "OpenCog Developer" opencog
RUN usermod -a -G sudo opencog
RUN echo '%sudo ALL=(ALL) NOPASSWD:ALL' >> /etc/sudoers

# video provides access to any GPU's on this device.
RUN usermod -a -G video opencog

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

# Big machines can manage a number of parallel sessions.
ENV OLLAMA_NUM_PARALLEL=12

# Wait longer for llama-server to start loading big models. The default
# five-minute timeout is too short when the model store sits on a slow
# network filesystem and the blob has to be read into RAM.
ENV OLLAMA_LOAD_TIMEOUT=30m

# Expose the ollama port.
EXPOSE 11434

# Run tini as PID1 and bash as PID2. tini will manage signals, etc.
ENTRYPOINT ["/usr/bin/tini", "--"]
CMD ["/bin/bash"]

ONBUILD USER root
