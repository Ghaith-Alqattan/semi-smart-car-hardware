# Car PC Controller (multi-file)

## Install

pip install -r requirements.txt

## Run

python main.py --port COM6

# or:

python main.py --port /dev/ttyUSB0

## Mobile App WebSocket URL

ws://<YOUR_LAPTOP_IP>:8765

## API (unchanged)

App -> PC:

- setFeature
- cruiseConfig
- manual
- spin
- autopark

PC -> App:

- telemetry packet (type=telemetry)
