set -eu
install -d /opt/scan-console
install -m644 known_hosts watch.py /opt/scan-console/
install -m755 relay-gpio.sh /opt/scan-console/
visudo -cf sudo-rule
install -m440 sudo-rule /etc/sudoers.d/scan-motion
install -m644 scan-*.service /etc/systemd/system/
systemctl daemon-reload
systemctl enable --now scan-web scan-link
