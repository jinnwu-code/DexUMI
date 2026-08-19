# Paxini Hardware Assembly Notes

This is the first-pass hardware checklist for starting Paxini tactile sensor work. It is intentionally conservative until we identify the exact physical sensor and communication board on the bench.

## Before Power

1. Identify the sensor model printed on the sensor or package.
2. Match the model to:
   - the `.stp` file in [paxini_package_inventory.md](paxini_package_inventory.md)
   - the corresponding coordinate `.xlsx`
3. Identify the communication board:
   - 10-channel SPI hub
   - single-channel serial converter board
   - high-speed communication board
4. Open the relevant communication-board usage guide from the local package.
5. Confirm voltage, connector orientation, and cable direction from the manual before applying power.

## Mechanical Handling

- Do not clamp or screw through the sensing surface.
- Add strain relief for the cable or flex section before moving the hand.
- Mount using the matching `.stp` geometry where possible.
- Avoid sharp bends immediately at the sensor exit.
- Keep the sensor surface clean; start tests with gentle finger contact, not tools or hard edges.

## Electrical Bring-Up Order

Use this order for the first live test:

1. Connect sensor to the vendor communication board.
2. Connect communication board to PC.
3. Confirm Windows sees the COM/USB device.
4. Run the vendor Python script or vendor PC app with no load on the sensor.
5. Trigger calibration.
6. Read resultant force.
7. Read distributed force.
8. Apply a light touch and confirm values change.

## What To Log

For each sensor/board combination, create a short note in `tactile_sensor/logs` or a future validation markdown with:

- date
- physical sensor model
- communication board type
- COM port
- baud rate
- script/app used
- calibration result
- idle reading
- light-touch reading
- any errors or disconnects

## Key Risk Areas

- Wrong communication-board type: the package includes multiple boards and examples.
- Wrong protocol variant: direct UART/SPI examples and communication-board Python examples use different framing.
- Connector orientation: do not assume pin-1 orientation from cable color alone.
- Force-surface damage: tactile arrays can be mechanically sensitive.
- Data interpretation: distributed force bytes need the matching coordinate spreadsheet before visualization.

## Next Hardware Milestone

The next useful milestone is a single-sensor bench test:

```text
sensor -> vendor communication board -> PC serial -> Python readout
```

Success criteria:

- serial port opens at `921600`
- calibration command returns success
- resultant-force command returns a stable 3-byte payload
- distributed-force command returns about `231` bytes
- light touch produces repeatable change in the returned data
