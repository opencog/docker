#! /bin/bash
#
# run-tmux.sh
#
# Run tmux with byobu to multiplex multiple terminals.
# This just opens a bunch of terminals, and nothing more.
# The terminal names are just a convention that seems handy
# for a generic workflow.
#
# Use F3 and F4 to switch between terminals. `man byobu` for more.
#
#------------------

# Work around an lxc-attach bug.
if [[ `tty` == "not a tty" ]]
then
	script -c $0 /dev/null
	exit 0
fi

# Use byobu so that the scroll bars actually work
byobu new-session -d -s 'strata' -n 'serve' \
	'echo -e "\nServer shell; say strata launch here.\n"; $SHELL'

# Management
tmux new-window -n 'mgmt' \
	'echo -e "\nManagement shell. Handy commands:\n\tstrata --version\n\tstrata doctor\n\tcurl http://localhost:8080/v1/models\n"; $SHELL'

# Top
tmux new-window -n 'stats' 'echo -e "\nStats. Run top here.\n"; $SHELL'

# Spare
tmux new-window -n 'spare' 'echo -e "\nSpare-use shell.\n"; $SHELL'

# Fix the annoying byobu display
echo "tmux_left=\"session\"" > $HOME/.byobu/status
echo "tmux_right=\"load_average disk_io date time\"" >> $HOME/.byobu/status
tmux attach
