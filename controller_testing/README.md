# Controller test application

Install the BLE dependency once:

```powershell
python -m pip install -r controller_process/requirements.txt
```

Then start the GUI from the project root:

```powershell
python controller_testing/app.py
```

Enter each watch's BLE address, select BNO055 and/or BMI270, and start its
controller. Each row represents an independent subprocess with its own local
REST API. The table shows approximate BNO055 and BMI270 sample rates, calculated
from received frames over the one-second status polling window. Select a row to
refresh its state, stop it, or pop a chosen number of received blocks.
Use **Stop measurement** to stop sampling while keeping the BLE connection and
controller running. The watch then waits for a sensor selection. Change the
checkboxes and choose **Apply sensor selection** to initialize those sensors and
resume sampling. The controller confirms the mask over BLE and reports any
mismatch in the log and row.

To save data while manually popping, select a row, enable **Save popped blocks
to CSV**, then choose a CSV file. Subsequent pops append rows to that file.
The CSV includes timestamps, sensor mask, BNO055 orientation in degrees, and
BMI270 acceleration in g. Without the checkbox enabled, popping behaves as
before and does not write a file.
