set -eu
dest=/www/server/panel/vhost/nginx/extension/robot.utell.asia/scan.conf
test ! -e "$dest"
if id scanlink >/dev/null 2>&1; then exit 1; fi
useradd --system --create-home --home-dir /var/lib/scanlink --shell /usr/sbin/nologin scanlink
install -d -m755 /var/lib/scanlink/.ssh
install -m644 authorized_keys /var/lib/scanlink/.ssh/
install -m600 scan.conf "$dest"
nginx -t && nginx -s reload
