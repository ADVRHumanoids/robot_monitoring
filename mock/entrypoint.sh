#!/bin/bash
set -eo pipefail
export PATH=/opt/venv/bin:$PATH
export PYTHONPATH=/opt/gui/src:/opt/gui/src/xbot2_gui_server/proto:/opt/mock:${PYTHONPATH:-}
if [[ -f /etc/mock-env.sh ]]; then source /etc/mock-env.sh; fi
source /opt/ros/jazzy/setup.bash
source /opt/mock_ws/install/setup.bash
case "${1:-}" in
  keys)
    if [ ! -s /keys/id_ed25519 ]; then
      ssh-keygen -q -t ed25519 -N '' -f /keys/id_ed25519
    fi
    chmod 600 /keys/id_ed25519
    ;;
  machine)
    printf 'export ROS_DOMAIN_ID=%q\nexport ROS_LOCALHOST_ONLY=0\nexport MOCK_NUM_JOINTS=%q\n' "$ROS_DOMAIN_ID" "${MOCK_NUM_JOINTS:-6}" > /etc/mock-env.sh
    install -o mock -g mock -m 600 /keys/id_ed25519.pub /home/mock/.ssh/authorized_keys
    ssh-keygen -A
    exec /usr/sbin/sshd -D -e -o PasswordAuthentication=no \
      -o KbdInteractiveAuthentication=no -o PermitRootLogin=no
    ;;
  gui)
    mkdir -p /root/.ssh /state
    # Host keys are learned only on this private, freshly created lab network.
    ssh-keyscan -T 5 robot perception > /root/.ssh/known_hosts
    cat > /root/.ssh/config <<'EOF'
Host robot perception
    ConnectTimeout 3
    ServerAliveInterval 2
    ServerAliveCountMax 2
EOF
    export CONCERT_LAUNCHER_SSH_KEY=/keys/id_ed25519
    export CONCERT_LAUNCHER_KNOWN_HOSTS=/root/.ssh/known_hosts
    exec python /opt/mock/gui.py
    ;;
  *) exec "$@" ;;
esac
