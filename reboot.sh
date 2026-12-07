set -e

ESP32_IP=192.168.18.198

curl -X POST http://${ESP32_IP}/api/reboot
