4DOF-Robotic-Arm-Jog-Teach\\ARM\_F1\\python\_app>python arm\_jog\_teach.py







You can run your arm\_jog\_teach.py file on Windows using Python and Command Prompt.



Follow these steps.



Step 1. Install Python

1\. Download Python from Official Python website. [Python website](https://www.python.org/downloads/?utm_source=chatgpt.com)

2\. Install Python.

3\. During installation, tick Add Python to PATH.

4\. Complete installation.



Step 2. Save your file

Save the uploaded file in a folder, for example:



Desktop/Robotic\_Arm/arm\_jog\_teach.py



Make sure the filename ends in .py, not .py.txt.

Step 3. Open Command Prompt

Open the folder where you saved the file.



Click the address bar, type cmd, and press Enter.



Step 4. Install the required library

Run:

python -m pip install pyserial





Wait until installation completes.



Step 5. Run your GUI

Enter:

python arm\_jog\_teach.py



Your robotic arm controller window should open.





ESP32 serial commands

Your Python file currently sends the following commands at 115200 baud, ending with a newline (\\n).

Command  	Function

POS	        Read joint positions

HOME	        Start homing

STOP	        Stop stepper motion

JOG,J1,5	Jog J1 by +5

JOG,J1,-5	Jog J1 by -5

JOG,J2,5	Jog J2 by +5

JOG,J2,-5	Jog J2 by -5

HOLD,J1,1,1	Hold J1 positive direction

HOLD,J1,-1,1	Hold J1 negative direction

RELEASE,J1	Release J1

HOLD,J2,1,1	Hold J2 positive direction

HOLD,J2,-1,1	Hold J2 negative direction

RELEASE,J2	Release J2

SERVO,J3,45	Set J3 to 45°

SERVO,J4,90	Set J4 to 90°

SERVO,GRIP,90	Open gripper

SERVO,GRIP,180	Close gripper

