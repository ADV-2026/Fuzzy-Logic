# AGENTS.md

Single-crate egui/eframe app: a self parking car or truck, which park backward into garage from any initial position

## Implementation

* The car/truck must be contolled by fuzzy logic controller.

* The initial position and angle is random selected at start

* The software should cntrol drive direction and steering angle

* The movement shall be started by hitting "Start" Button

## Combined Project

This project should be combined from two single projects - fuzzyauto and fuzzytruck.

The user shall be able to select Car/Truck and Backward/Parallel Parking method.

Default Car Type is Truck and default parking methos is Backward

Source needs to be placed into src folder where two subfolders created - car and truck for diferent fuzyz controllers.

## GUI

```
+------------------------------------------------+-------------------------+
|                                                | Auto Type - Car/Truck   |
|                                                | Park Type - Back/Parall |
|                                                | ----------------------- |
|                                                |                         |
|                                                | Vehicle Angle           |
|            +-------+                           |                         |
|            |  CAR  |                           | Steering Wheel          |
|            +-------+                           |                         |
|                                                |                         |
|                                                | =   START   =           |
|                                                | = RANDOMIZE =           |
|                                                |                         |
|                                                |                         |
|                     | GARAGE |                 |                         |
+------------------------------------------------+-------------------------+
```

