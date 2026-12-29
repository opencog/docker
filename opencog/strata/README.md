

Hints and Notes
===============

Run
---
Cheat-sheet:
```
nvtop
docker start -i astra
./run-tmux.sh
strata launch --list-presets
strata launch --preset "my-foobar-preset"
strata launch --model GSQ-RCO-IQ3_S --family qwen4-35b-a3b --context 512k --tune skip --access lan --port 8080 --drafting dflash2
```

`--access lan` binds the server to the network, so other containers
(e.g. the opencode container) can reach it on the published port.
`--access local` binds loopback only, reachable from this container alone.

Models are stored in `~/.local/share/strata`
Presets are stored in `~/.config/strata`

Common issues
=============

What's the best model?
----------------------
* Nov 2026: Inkling 2 Mini from Thinking Machines is a 26.4B Looped MoE
  (5.4B active) Beats ... everything it's size. But slow and crashy(?)
* Dec 2026: Qwen4-35B-A3B GSQ-RCO-IQ3_S with DFlash2
  Use Strata. Put trunk in VRAM, run per-layer encoding (PLE) in
  system RAM. Use the int8 PLE if you have 21 GB RAM free for it.

Monitoring
----------
The following command line tools:
* `nvidia-smi` and `nvtop` to see GPU stats

Docker won't start
------------------
To fix the error message below:

```
docker start -i astra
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
