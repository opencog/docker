

Hints and Notes
===============

Run
---
```
docker start -i aol
./run-tmux.sh
ollama serve &
ollama list
ollama run bonsai-2:27b
```

For coding:
```
curl -fsSL https://opencode.ai/v2/install.sh | bash
opencode --version
```

Common issues
=============

What's the best model?
----------------------
* Nov 2026: Inkling 2 Mini from Thinking Machines is a 26.4B Looped MoE
  (5.4B active) Beats ... everything it's size. But slow and crashy(?)

Truncated output
----------------
The `bonsai-2:27b` model does a lot of thinking; this burns through the
output token cap in ollama (which defaults to 128). Bump this up.
Also increase the context window while we are at it. This model supports
a 262K context window; ollama defaults to something tiny.
```
/set parameter num_predict 2048
/set parameter num_ctx 16384
```


Docker wont start
-----------------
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
