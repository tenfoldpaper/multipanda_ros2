#!/usr/bin/env bash
# *********************************************************
# Creates the "developer" user with the UID/GID of the host user, then runs the given
# command as that user. HOST_UID and HOST_GID are set by the ./run script.
# *********************************************************
set -e

USER_NAME=developer
USER_HOME=/home/$USER_NAME
HOST_UID=${HOST_UID:-1000}
HOST_GID=${HOST_GID:-1000}
READY_FILE=/run/developer_ready

rm -f "$READY_FILE"

# The user already exists if the container is restarted
if ! id "$USER_NAME" >/dev/null 2>&1; then
    getent group "$HOST_GID" >/dev/null || groupadd --gid "$HOST_GID" "$USER_NAME"
    # --no-log-init: with large UIDs (e.g. LDAP accounts) lastlog/faillog would become huge
    # --non-unique:  allows UID 0 (rootless Docker or running as root)
    useradd --no-log-init --non-unique --no-create-home --home-dir "$USER_HOME" \
        --uid "$HOST_UID" --gid "$HOST_GID" --shell /bin/bash --groups sudo "$USER_NAME"
    echo "$USER_NAME:123" | chpasswd

    # Docker creates the parent folders of the mounted repository as root. Only these are
    # changed, never the repository itself.
    mkdir -p "$USER_HOME/multipanda_ws/src"
    cp -r --update=none /etc/skel/. "$USER_HOME/"
    chown "$HOST_UID:$HOST_GID" "$USER_HOME" "$USER_HOME/multipanda_ws"
    find "$USER_HOME" -maxdepth 1 -name '.*' -exec chown -R "$HOST_UID:$HOST_GID" {} +
fi

touch "$READY_FILE"
exec gosu "$USER_NAME" "$@"
