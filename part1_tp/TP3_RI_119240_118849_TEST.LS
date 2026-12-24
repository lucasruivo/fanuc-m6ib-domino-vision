/PROG  TP3_RI_119240_118849_TEST
/ATTR
OWNER		= MNEDITOR;
COMMENT		= "";
PROG_SIZE	= 2304;
CREATE		= DATE 26-12-03  TIME 17:06:30;
MODIFIED	= DATE 26-12-10  TIME 17:00:22;
FILE_NAME	= ;
VERSION		= 0;
LINE_COUNT	= 50;
MEMORY_SIZE	= 2752;
PROTECT		= READ_WRITE;
TCD:  STACK_SIZE	= 0,
      TASK_PRIORITY	= 50,
      TIME_SLICE	= 0,
      BUSY_LAMP_OFF	= 0,
      ABORT_REQUEST	= 0,
      PAUSE_REQUEST	= 0;
DEFAULT_GROUP	= 1,*,*,*,*;
CONTROL_CODE	= 00000000 00000000;
/MN
   1:  UFRAME_NUM=1 ;
   2:  UTOOL_NUM=1 ;
   3:  OVERRIDE=50% ;
   4:  R[20:robCOMM]=0    ;
   5:  R[21:robCOMM]=2    ;
   6:J P[1] 20% FINE    ;
   7:  CALL HANDOPEN    ;
   8:  LBL[1] ;
   9:  R[20:robCOMM]=R[20:robCOMM]+1    ;
  10:J P[2] 30% CNT30    ;
  11:L P[3] 150mm/sec FINE    ;
  12:  CALL HANDCLOS    ;
  13:L P[2] 200mm/sec CNT20    ;
  14:J P[4] 30% CNT30    ;
  15:C P[5]    
    :  P[6] 200mm/sec CNT30    ;
  16:J P[7] 20% FINE    ;
  17:L P[8] 150mm/sec FINE    ;
  18:  CALL HANDOPEN    ;
  19:L P[7] 200mm/sec CNT20    ;
  20:J P[1] 20% CNT30    ;
  21:J P[9] 20% FINE    ;
  22:L P[10] 100mm/sec FINE    ;
  23:  CALL HANDCLOS    ;
  24:L P[9] 150mm/sec CNT30    ;
  25:C P[11]    
    :  P[12] 200mm/sec CNT30    ;
  26:J P[7] 20% FINE    ;
  27:L P[13] 100mm/sec FINE    ;
  28:  CALL HANDOPEN    ;
  29:L P[7] 200mm/sec CNT20    ;
  30:J P[1] 20% CNT50    ;
  31:J P[14] 20% CNT20    ;
  32:L P[15] 150mm/sec FINE    ;
  33:  CALL HANDCLOS    ;
  34:J P[16] 20% FINE    ;
  35:L P[18] 150mm/sec CNT30    ;
  36:J P[17] 20% FINE    ;
  37:L P[19] 100mm/sec FINE    ;
  38:  CALL HANDOPEN    ;
  39:L P[17] 150mm/sec CNT30    ;
  40:J P[1] 30% FINE    ;
  41:J P[20] 20% CNT50    ;
  42:L P[21] 150mm/sec FINE    ;
  43:  CALL HANDCLOS    ;
  44:L P[20] 150mm/sec CNT50    ;
  45:J P[22] 40% FINE    ;
  46:J P[23] 10% FINE    ;
  47:C P[24]    
    :  P[25] 200mm/sec FINE    ;
  48:J P[26] 20% FINE    ;
  49:  CALL HANDOPEN    ;
  50:J P[1] 30% FINE    ;
/POS
P[1]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   850.011  mm,	Y =    -2.864  mm,	Z =   276.263  mm,
	W =  -179.364 deg,	P =      .210 deg,	R =   -91.289 deg
};
P[2]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   840.684  mm,	Y =  -210.569  mm,	Z =   250.570  mm,
	W =   179.455 deg,	P =      .187 deg,	R =   -90.445 deg
};
P[3]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   840.681  mm,	Y =  -210.566  mm,	Z =    99.881  mm,
	W =   179.453 deg,	P =      .189 deg,	R =   -90.446 deg
};
P[4]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   840.686  mm,	Y =  -224.735  mm,	Z =   250.562  mm,
	W =  -129.902 deg,	P =      .604 deg,	R =  -106.288 deg
};
P[5]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   914.496  mm,	Y =    19.419  mm,	Z =   285.052  mm,
	W =  -138.993 deg,	P =     -.106 deg,	R =   -90.417 deg
};
P[6]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   843.262  mm,	Y =   220.837  mm,	Z =   274.138  mm,
	W =  -154.211 deg,	P =    -2.497 deg,	R =   -80.969 deg
};
P[7]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   825.278  mm,	Y =   235.026  mm,	Z =   242.237  mm,
	W =   179.626 deg,	P =      .674 deg,	R =     2.095 deg
};
P[8]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   825.279  mm,	Y =   235.034  mm,	Z =    98.226  mm,
	W =   179.627 deg,	P =      .673 deg,	R =     2.095 deg
};
P[9]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   744.616  mm,	Y =  -479.353  mm,	Z =   201.305  mm,
	W =   179.712 deg,	P =      .702 deg,	R =     2.095 deg
};
P[10]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   744.621  mm,	Y =  -479.346  mm,	Z =    84.135  mm,
	W =   179.715 deg,	P =      .702 deg,	R =     2.095 deg
};
P[11]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   500.286  mm,	Y =  -311.722  mm,	Z =   195.249  mm,
	W =   179.715 deg,	P =      .701 deg,	R =     2.093 deg
};
P[12]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   716.285  mm,	Y =  -144.222  mm,	Z =   195.243  mm,
	W =   179.716 deg,	P =      .703 deg,	R =     2.094 deg
};
P[13]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   825.276  mm,	Y =   235.033  mm,	Z =   123.570  mm,
	W =   179.628 deg,	P =      .676 deg,	R =     2.099 deg
};
P[14]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   718.505  mm,	Y =  -306.037  mm,	Z =   459.560  mm,
	W =  -141.828 deg,	P =     1.835 deg,	R =   -98.008 deg
};
P[15]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   718.507  mm,	Y =  -306.036  mm,	Z =    38.308  mm,
	W =  -141.828 deg,	P =     1.833 deg,	R =   -98.008 deg
};
P[16]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   847.650  mm,	Y =  -301.275  mm,	Z =   150.570  mm,
	W =   179.571 deg,	P =      .950 deg,	R =     2.093 deg
};
P[17]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   823.258  mm,	Y =    94.582  mm,	Z =   279.068  mm,
	W =  -141.917 deg,	P =     -.772 deg,	R =     2.062 deg
};
P[18]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   823.256  mm,	Y =    94.584  mm,	Z =   279.064  mm,
	W =   179.622 deg,	P =      .680 deg,	R =     2.097 deg
};
P[19]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   823.261  mm,	Y =    94.584  mm,	Z =   100.052  mm,
	W =  -141.916 deg,	P =     -.774 deg,	R =     2.060 deg
};
P[20]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   685.856  mm,	Y =  -345.913  mm,	Z =   270.600  mm,
	W =  -179.364 deg,	P =      .214 deg,	R =   -91.288 deg
};
P[21]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   685.859  mm,	Y =  -345.914  mm,	Z =   101.359  mm,
	W =  -179.363 deg,	P =      .214 deg,	R =   -91.289 deg
};
P[22]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   826.036  mm,	Y =   172.301  mm,	Z =   168.782  mm,
	W =  -179.497 deg,	P =      .214 deg,	R =     -.333 deg
};
P[23]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   826.033  mm,	Y =   172.300  mm,	Z =   168.775  mm,
	W =   145.057 deg,	P =     -.015 deg,	R =     -.397 deg
};
P[24]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   826.032  mm,	Y =   172.325  mm,	Z =   168.768  mm,
	W =   179.873 deg,	P =      .212 deg,	R =     -.335 deg
};
P[25]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   826.037  mm,	Y =   172.328  mm,	Z =   168.755  mm,
	W =  -141.767 deg,	P =      .374 deg,	R =     -.132 deg
};
P[26]{
   GP1:
	UF : 1, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X =   858.642  mm,	Y =   349.356  mm,	Z =    87.787  mm,
	W =  -143.037 deg,	P =   -31.704 deg,	R =      .414 deg
};
/END