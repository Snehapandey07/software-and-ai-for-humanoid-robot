# Decisions

  -----------------------------------------------------------------------
  Date              Decision          Why               Agreed with
  ----------------- ----------------- ----------------- -----------------
  2026-12-22        Test joint        No PCB or         Own decision
                    control in        firmware needed,  
                    PyBullet before   and no risk to    
                    using hardware    servos            

  2026-12-22        All joint         Hardware can be   Own decision
                    movement goes     added later in    
                    through           one place         
                    set_joint()                         

  2026-12-22        Imitation uses    Already           Team
                    the pretrained    available;        
                    PoseCap model     handled           
                                      separately from   
                                      my work           
  -----------------------------------------------------------------------

## Open questions

-   Final demo goal and deadline
-   Who writes the ESP32 firmware
-   Laptop to ESP32 link: wireless or USB serial
-   Message format, joint IDs and units
-   Servo models and power supply
-   PoseCap output: which joint angles, in what units
