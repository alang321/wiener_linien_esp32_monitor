ARDUINO_CLI := .arduino-cli/bin/arduino-cli --config-file arduino-cli.yaml
FQBN        := esp32:esp32:esp32s3:USBMode=hwcdc,CDCOnBoot=cdc,PartitionScheme=default_8MB,FlashMode=dio,FlashSize=16M,PSRAM=opi
SKETCH      := sketch
BUILD_DIR   := build
PORT        ?= $(firstword $(wildcard /dev/ttyACM* /dev/ttyUSB*))
HOST        ?= wienerlinien.local

.PHONY: build flash monitor ports ota preview clean

build:
	$(ARDUINO_CLI) compile --fqbn $(FQBN) --output-dir $(BUILD_DIR) $(SKETCH)

preview:
	python3 tools/render_preview.py $(BUILD_DIR)/preview.png

ports:
	$(ARDUINO_CLI) board list

flash: build
	@if [ -z "$(PORT)" ]; then echo "No USB serial port found (/dev/ttyACM* or /dev/ttyUSB*). Plug in the board or pass PORT=/dev/..."; exit 1; fi
	$(ARDUINO_CLI) upload -p $(PORT) --fqbn $(FQBN) --input-dir $(BUILD_DIR)

monitor:
	@if [ -z "$(PORT)" ]; then echo "No USB serial port found. Pass PORT=/dev/..."; exit 1; fi
	$(ARDUINO_CLI) monitor -p $(PORT) --config baudrate=115200

ota: build
	@echo "Uploading $(BUILD_DIR)/sketch.ino.bin to http://$(HOST)/update ..."
	curl -fS -F "firmware=@$(BUILD_DIR)/sketch.ino.bin" "http://$(HOST)/update"
	@echo ""

clean:
	rm -rf $(BUILD_DIR)
