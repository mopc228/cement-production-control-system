
FT102_PV       := ZT102_PV * C_FLOW_PER_MM;          (* water flow, m3/h    *)
FCV102_POS_PCT := ZT102_PV / C_STROKE_MM * 100.0;    (* valve opening, %    *)
ZIC102_OUT_PCT := ZIC102_OUT / C_UMAX_V * 100.0;     (* output, % of 5 V    *)
SIM_TIME_MS    := DINT_TO_REAL(SIM_STEPS) * C_DT_S * 1000.0;  (* valve model time, ms *)
