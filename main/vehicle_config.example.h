// Copy this file to vehicle_config.h (git ignores it) and set your car's VIN.
// The VIN is kept out of the repo because the repo is public.
#ifndef VEHICLE_CONFIG_H
#define VEHICLE_CONFIG_H

#define TESLA_VIN "PUT_YOUR_17_CHARACTER_VIN_HERE" // the startup check rejects this until it is replaced

// 1 if the steering wheel is on the right (UK, Ireland, Australia, Japan), 0 if it is on the left.
// Picks which front seat the driver's seat heater command heats.
#define TESLA_RIGHT_HAND_DRIVE 0

#endif // VEHICLE_CONFIG_H
