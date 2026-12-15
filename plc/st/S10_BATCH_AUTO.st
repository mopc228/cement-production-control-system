DT_OK := (DT105_PV >= DT105_SP - C_DT_TOL) AND (DT105_PV <= DT105_SP + C_DT_TOL);

BATCH_T1 (IN := (BATCH_STEP = 4) AND SIM_RUN, PT := T#10s);            
BATCH_T2 (IN := (BATCH_STEP = 4) AND DT_OK AND SIM_RUN, PT := T#3s); 
BATCH_T3 (IN := (BATCH_STEP = 4) AND SIM_RUN, PT := T#60s);            

IF ESD_ACT OR NOT ZIC102_AUTO THEN
    BATCH_STEP := 0;
ELSIF SIM_RUN THEN
    CASE BATCH_STEP OF
    0:  
        ZIC102_SP := 0.0;
        IF LINE_ON AND RAW_READY THEN
            BATCH_STEP := 1;
        END_IF;

    1:  
        ZIC102_SP := 0.0;
        IF NOT (LINE_ON AND RAW_READY) THEN
            BATCH_STEP := 0;
        ELSIF LT106_PV >= C_LT_FULL THEN
            BATCH_STEP := 4;
        ELSE
            BATCH_DV := (C_LT_FULL - LT106_PV) / 100.0 * C_TK_M3;            
            BATCH_VS := C_TK_M3 / 100.0 * (DT105_SP * C_LT_FULL - DT105_PV * LT106_PV
                        - 1000.0 * (C_LT_FULL - LT106_PV)) / (C_RHO_SOLID - 1000.0); 
            IF BATCH_VS < 0.0      THEN BATCH_VS := 0.0;      END_IF;
            IF BATCH_VS > BATCH_DV THEN BATCH_VS := BATCH_DV; END_IF;
            WATER_NEED := BATCH_DV - BATCH_VS;                                 
            WATER_TOT  := 0.0;
            IF WATER_NEED > 0.5 THEN
                ZIC102_SP  := WATER_SP;
                BATCH_STEP := 2;
            ELSE
                BATCH_STEP := 3;
            END_IF;
        END_IF;

    2: 
        IF ZIC102_SP < 0.5 THEN ZIC102_SP := 0.5; END_IF;
        WATER_SP := ZIC102_SP;
        IF NOT (LINE_ON AND RAW_READY) THEN
            ZIC102_SP  := 0.0;
            BATCH_STEP := 0;
        ELSIF LT106_PV >= C_LT_FULL THEN
            ZIC102_SP  := 0.0;
            BATCH_STEP := 4;
        ELSIF WATER_TOT >= WATER_NEED - C_WATER_PRE THEN
            ZIC102_SP  := 0.0;
            BATCH_STEP := 3;
        END_IF;

    3:  
        ZIC102_SP := 0.0;
        IF NOT (LINE_ON AND RAW_READY) THEN
            BATCH_STEP := 0;
        ELSIF LT106_PV >= C_LT_FULL THEN
            IF WATER_NEED > 0.5 THEN
                C_WATER_PRE := C_WATER_PRE + 0.5 * (WATER_TOT - WATER_NEED);
                IF C_WATER_PRE < 0.0  THEN C_WATER_PRE := 0.0;  END_IF;
                IF C_WATER_PRE > 10.0 THEN C_WATER_PRE := 10.0; END_IF;
            END_IF;
            BATCH_STEP := 4;
        END_IF;

    4:  
        ZIC102_SP := 0.0;
        IF BATCH_T1.Q AND BATCH_T2.Q AND KILN_READY THEN
            BATCH_STEP := 5;
        END_IF;

    5:  
        ZIC102_SP := 0.0;
        IF LT106_PV <= C_LT_EMPTY THEN
            BATCH_NO   := BATCH_NO + 1;
            BATCH_STEP := 1;
        END_IF;

    ELSE
        BATCH_STEP := 0;
    END_CASE;
END_IF;

BATCH_ALM := (BATCH_STEP = 4) AND BATCH_T3.Q AND NOT DT_OK;

