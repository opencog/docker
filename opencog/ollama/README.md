

Hints and Notes
===============

Run
---
```
nvtop
docker start -i aol
./run-tmux.sh
OLLAMA_KEEP_ALIVE=-1 ollama serve &
ollama list
ollama show bonsai-2:27b
ollama run bonsai-2:27b
curl http://localhost:11434/api/tags
```

For coding:
```
curl -fsSL https://opencode.ai/v2/install | bash
vi ~/.config/opencode/opencode.jsonc
opencode --version
```
Opencode sessions are in ` ~/.local/share/opencode/opencode.db` (sqlite3)

**[OpenHands](https://github.com/OpenHands/OpenHands)**

Common issues
=============

What's the best model?
----------------------
* Nov 2026: Inkling 2 Mini from Thinking Machines is a 26.4B Looped MoE
  (5.4B active) Beats ... everything it's size. But slow and crashy(?)
* Dec 2026: Qwen4-35B-A3B Q4_K_M
  Suggest use Strata Put trunk in VRAM, run per-layer encoding (PLE) in
  system RAM. Use the "Balanced" pack.

Monitoring
----------
The following command line tools:
* `nvidia-smi` and `nvtop` to see GPU stats
* `ollama ps`
* `curl http://localhost:11434/api/ps`

Truncated output
----------------
The `bonsai-2:27b` model does a lot of thinking; this burns through the
output token cap in ollama (which defaults to 128). Bump this up.
Also increase the context window while we are at it. This model supports
a 262K context window; ollama defaults to something tiny.

Before starting ollama:
```
export OLLAMA_CONTEXT_LENGTH=262144
```
From the model:
```
/set parameter num_predict 4096
/set parameter num_ctx 65536
```

Custom models
-------------
Tuned Modelfiles for custom models ship in ~/models/. A Modelfile is
like a Dockerfile for a model. For example, ~/models/big-qwen4-model:
```
FROM jsy7787/qwen4-35b-a3b-UD-Q4_K_M
PARAMETER num_predict -1
PARAMETER num_ctx 1048576
```
Install it into ollama:
```
ollama create big-qwen4-model -f ~/models/big-qwen4-model
```
and run it:
```
ollama run big-qwen4-model
```
Cautions:
* `ollama create` pulls the FROM base model automatically on the first
  run; this can be a large download, once per model store.
* The created model lives in ~/.ollama; symlink that into a persistent
  volume and it will survive container recreation.
* big-qwen4-model uses a one-million-token context window; it is tuned
  for the big-RAM machines, not for small-VRAM boxes.


Ollama stopped working
----------------------
Probably because `systemctl daemon-reload` blew away the GPU cgroupfs.
Short-term fix:
```
docker stop <container>
docker start <container>
docker attach <container>
```

Permanent solution: disable default systemd management of cgroupfs,
and force docker to handle it directly. Add following to
`/etc/docker/daemon.json`:
```
{ "exec-opts": ["native.cgroupdriver=cgroupfs"] }
```


Docker won't start
------------------
To fix the error message below:

```
docker start -i aol
Error response from daemon: could not select device driver "" with capabilities: [[gpu]]
```
Solution:

Is `nvidia-ctk` installed?
```
nvidia-ctk --version
```
If not, get the keyring, install.
```
wget -qO- https://nvidia.github.io/libnvidia-container/gpgkey | \
  sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg

wget -qO- https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | \
  sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | \
  sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list

sudo apt-get update
sudo apt-get install nvidia-container-toolkit
```
Then
```
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

Capture to file
---------------
Capture and view an ollama session:
```
script -c "ollama run bonsai-2:27b" -O chatlog.txt
less -R chatlog.txt
```
