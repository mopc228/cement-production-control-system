IF SIM_RUN THEN
    REG_ACTIVE := ZIC102_AUTO AND NOT VLV_CLOSE;

    ALM_T1 (IN := REG_ACTIVE AND (ZIC102_OUT >= C_UMAX_V), PT := T#5s);
    ALM_T2 (IN := REG_ACTIVE AND (ZIC102_OUT <= C_UMIN_V), PT := T#5s);
    
    ALM_T3 (IN := ((REG_ACTIVE AND (ZIC102_SP > 0.2))
               OR (NOT ZIC102_AUTO AND NOT VLV_CLOSE AND (ZIC102_MAN > 0.5)))
               AND (ZT102_PV < 0.1), PT := T#3s);

    ZIC102_SAT_HI := ALM_T1.Q;                      
    ZIC102_SAT_LO := ALM_T2.Q;                     
    ZT102_LO      := ALM_T3.Q;                   
    ZT102_HI      := ZT102_PV > 2.9;             

    LT106_LO := M101_CMD AND NOT AGIT_PERMIT;        
    LT106_HI := INFLOW_TRIP;                       
    DT105_LO := KILN_FEED AND (DT105_PV < C_DT_LO);  
    DT105_HI := KILN_FEED AND (DT105_PV > C_DT_HI);
END_IF;

ALARM_ANY := LT106_LO OR LT106_HI OR DT105_LO OR DT105_HI
          OR ZIC102_SAT_HI OR ZIC102_SAT_LO OR ZT102_HI OR ZT102_LO
          OR BATCH_ALM OR ESD_ACT;
