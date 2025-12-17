HOW TO RUN     
The `facility_sim.launch.py ` (dev)should be run first.     [STARTUP]           

      
After all the nodes are instantiated the `navigation.launch.py` (dev) should be run.   [NAVIGATION]          

     
Then, after waiting some seconds to let the nav2 node to sync, the moveit launch file should be run: `ur_moveit.launch.py` (ur_moveit_config)                                         [TRAJECTORY PLANNING AND EXECUTION]          

     
At last the two nodes `env_server.cpp` and `mobile_mission.cpp` are meant to be run:        

     
`ros2 run dev environment_server `    [ENV DOOR HANDLING AND PAYLOAD TELEPORT]      


     
`ros2 run dev mobile_mission`         [NAVIGATION MISSION]      

     

The only file remaining is the `planExecute.launch.py` (dev)     [MANIPULATOR'S TASK]    

