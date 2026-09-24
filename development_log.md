# 最小工程v0.1搭建完毕
    

## 工程结构梳理

 

~~Top-level experimental operation coordinator~~

    ~
    |---MorphFlightLab/     #truth robot relate source   
    |   |---core/               #about real Robot's math ,physical,contral, computer,state,command...
    |   |   |---build
    |   |   |---include     
    |   |   |---tests           #verify the confirmed results
    |   |    
    |   |---scripts/
    |   |   |---build_core.sh   #auto build sh add relate source code 
    |   |
    |   |---docs/
    |     
    |---ros2_ws/            #later associate with MorphFlight into ROS ecosystem 
    |   |---build/
    |   |---install/
    |   |---src/
    |   |---log/
    |     
    |---ws_pj_bridge/       #this ROS2 place used for connct to Windows11 PJ4 show and some other mcp try?
    |   |---build/
    |   |---install/
    |   |---src/
    |   |---log/
    |   