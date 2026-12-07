set -e

ESP32_IP=192.168.18.198

curl -v -X POST --data-binary @/home/markchang/zephyr-playground/ESP32-C6-LCD-147/build/app/zephyr/zephyr.signed.bin \
  -H "Content-Type: application/octet-stream" \
  http://${ESP32_IP}/api/ota
