#### **Section 1**

##### **1.2 Setting Up the Robot Connection:**

Run the three powershell commands (NOTE: the BUSID may not be 2-1 for you)
usbipd list

usbipd bind --busid 2-1

usbipd attach --wsl --busid 2-1

Then run conn\_mirobot in the ubuntu terminal while cd'd into the ros workspace.

##### 

#### **Section 2**

##### **3.2: Running your Robot using the provided GUI**

1. You will need four terminals total, all ubuntu, and all running as an administrator. All cd into the ros workspace, Colcon build and source in each of the terminals.



2\. First terminal, run this command: **ros2 launch mirobot\_description robot\_description.launch.py**

 	This is the launch file, it does most of the work, and launches RViz.



3\. Second terminal, run this command: **ros2 service call /mirobot/home std\_srvs/srv/Empty**

 	This is a one-time run, it homes the robot. It sometimes refuses to move if you don't do this first.



4\. AFTER ROBOT HOMING IS DONE, Third terminal, run this command: **ros2 run joint\_state\_publisher\_gui joint\_state\_publisher\_gui --ros-args -r joint\_states:=/gui/joint\_state**

 	This opens the gui for controller the robot (the sliders) with a remap. Not entirely sure why you remap it though.



5\. Fourth terminal, run this command: **ros2 run mirobot\_control gui\_bridge**

 	This runs the translator from the gui to the robot, so the robot should now move as you adjust the sliders, both in RViz and in real life.





##### **Step 4.3: Moving your Robot using Cartesian Coordinate**

1. Need two terminals for this, again run as administrator. All cd'd into ros workspace, make sure mirobot is successfully connected, and colcon build and source.



2\. First terminal, run this command: **ros2 launch mirobot\_description robot\_description.launch.py**

 	This is the launch file, it does most of the work, and launches RViz.



3\. Second terminal, first run this command: **ros2 service call /mirobot/home std\_srvs/srv/Empty**

 	This is a one-time run, it homes the robot. It sometimes refuses to move if you don't do this first.



4\. Once that ends, in the same terminal, run this: **ros2 run mirobot\_control mirobot\_cartesian\_sender**

Both terminals show important outputs. The terminal you ran the launch file in shows if it succeeded (should all succeed)


 	The second terminal shows what step it is on and the goal position.



##### **Step 5: Pure Pursuit**

1. Now that the launch files are fully updated, the only thing necessary to run the pure pursuit is to run the launch file: **ros2 launch mirobot\_description robot\_description.launch.py**



**Note: GUI Speed of 5 and a Resolution of 2 is recommended.** 



