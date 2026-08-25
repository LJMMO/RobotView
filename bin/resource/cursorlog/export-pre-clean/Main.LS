/PROG  Main
/ATTR
OWNER		= MNEDITOR;
COMMENT		= "RobotView export";
PROG_SIZE	= 0;
CREATE		= DATE 31-12-14  TIME 12:00:00;
MODIFIED	= DATE 31-12-14  TIME 12:00:00;
FILE_NAME	= ;
VERSION		= 0;
LINE_COUNT	= 12;
MEMORY_SIZE	= 0;
PROTECT		= READ_WRITE;
TCD:  STACK_SIZE	= 0,
      TASK_PRIORITY	= 50,
      TIME_SLICE	= 0,
      BUSY_LAMP_OFF	= 0,
      ABORT_REQUEST	= 0,
      PAUSE_REQUEST	= 0;
DEFAULT_GROUP	= 1,*,*,*,*,*,*;
CONTROL_CODE	= 00000000 00000000;
/MN
   1:  UFRAME_NUM=0 ;
   2:  ! UF0:0.0,0.0,0.0,0.0, ;
   3:  ! 0.0,0.0 ;
   4:  UTOOL_NUM=1 ;
   5:  ! UT1:0.0,0.0,0.0,0.0, ;
   6:  ! 0.0,0.0 ;
   7:  ! Sample export from R ;
   8:  ! obotView ;
   9:J P[1] 20% FINE ;
  10:L P[2] 500mm/sec FINE ;
  11:  WAIT  1.50(sec) ;
  12:  DO1=ON ;
/POS
P[1]{
   GP1:
    UF : 0, UT : 1,
	J1=    0.000 deg,	J2=    -30.000 deg,	J3=    45.000 deg,
	J4=    0.000 deg,	J5=    75.000 deg,	J6=    0.000 deg
};
P[2]{
   GP1:
    UF : 0, UT : 1,        CONFIG : 'N U T, 0, 0, 0',
	X =   450.000  mm,	Y =    50.000  mm,	Z =   480.000  mm,
	W =   180.000 deg,	P =     0.000 deg,	R =    90.000 deg
};
/END
