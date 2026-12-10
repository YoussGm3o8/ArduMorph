# The app

The app has one window. The left side has the form. The right side has the drawing, the results and the buttons.
The desktop app and the browser app are the same, but the browser app has no **Train the model** section.

## Make a tune

![First-flight tune](images/app-tune.png)

1. Fill in the ten values from the parts list, or click **Example**.
2. Read the line below the drawing. It shows the hover throttle and the thrust-to-weight ratio at the minimum and the maximum mass.
   A warning shows if a value is not possible, for example if two propellers touch.
3. Click **Make the first-flight tune**. A tune takes some seconds.
4. Click each **Save** button and save the three files.
5. Do the steps that the app shows.

The letters in the drawing are the letters of the Mission Planner motor test. Each letter must turn the motor at that position.

To keep the values, click **Save...**. The app writes a specification file (`.toml`). Click **Open...** to load it again.

## Make the final tune

1. Fly one hover with stick movements. The app shows the steps after the first-flight tune.
2. Click **Open flight log...** and select the `.bin` file of that flight.
3. Read the result: the measured hover throttle, the response of each axis and the motor lag.
4. Click **Make the final tune**. Save the three files again.

If you change a value after you open the log, the app removes the measured values. Then open the log again.

## More details

Click **More details** to give more values:

- the weight of a propeller, a motor and the battery;
- the thrust of one motor;
- the payload position;
- the inertia from a CAD model;
- ESC telemetry.

These values are optional. An empty box shows the estimate in grey.

## Custom layout

![Custom layout](images/app-custom.png)

Select **Custom layout** in **Frame**. The table then shows one row for each motor.

- Click the drawing to add a motor at that position. The position snaps to 10 mm.
- Click a motor to select it. Its row becomes grey, and the line below the drawing shows its position and spin.
- Type the positions in mm from the centre of gravity: forward, right and down.
- Select the spin of each motor: CW or CCW, seen from above.
- Click **Remove** to delete a motor.

Motor 1 is output 1 of the flight controller. A custom layout uses the Lua script as its motor mixer (`FRAME_CLASS` 17).

## Wing

![Vehicle with a wing](images/app-wing.png)

1. Click **Wing**, then select **This drone has a wing**.
2. Fill in the span, the area, the angle to the rotor plane, the weight, the cruise airspeed and the position of the wing.
3. Look at the 3D view below the drawing. Drag it to turn it. The thick line is the leading edge.
4. Click **Make the tune**. The tune takes about 10 s in the desktop app and about 15 s in the browser app.

A vehicle with a wing has no first-flight tune and no calibration from a flight log. Refer to [Vehicles with a wing](wing.md).

## Train the model (desktop app only)

The model gives the start gains of each tune. Train it again only when you change the method.

1. Click **Train the model**.
2. Set the number of vehicles and the seed. 5000 vehicles take hours without a GPU.
3. Click **Train...** and select the file for the model.
4. After the training, the tunes use the new model. Click **Use a model...** to select a model file later.

Click **Stop** to end a long tune or a training.
