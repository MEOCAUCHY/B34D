#include "rtklib.h"
#include<stdbool.h>

/* #define AGSYNC1    78     */   /* gter message sync code 1 "R"  N 78*/
/* #define AGSYNC2    66     */    /* gter message sync code 2 "a"  B 66*/
#define AGSYNC1    82        /* gter message sync code 1 "R"  R 78*/
#define AGSYNC2    97        /* gter message sync code 2 "a"  a 66*/

#define SPEED_OF_LIGHT 299792458.0  // [m/s]
#define GPS_WEEKSEC 604800  // Number of seconds in a week
#define NS_TO_S 1e-9 
#define BDST_TO_GPST 14 //Leap seconds difference between BDST and GPST
#define DAYSEC 86400
#define CURRENT_GPS_LEAP_SECOND 18
#define GLOT_TO_UTC 10800  // Time difference between GLOT and UTC in seconds
#define ADR_STATE_VALID 0x00000001
#define STATE_GAL_E1C_2ND_CODE_LOCK 0x00000800
#define STATE_GAL_E1B_PAGE_SYNC 0x00001000
#define STATE_CODE_LOCK 0x00000001
#define STATE_TOW_DECODED 0x00000008
#define STATE_GLO_TOD_DECODED 0x00000080
#define STATE_MSEC_AMBIGUOUS 0x00000010
#define STATE_GAL_E1BC_CODE_LOCK 0x00000400
#define STATE_GAL_E1C_2ND_CODE_LOCK 0x00000800


#define U1(p) (*((uint8_t *)(p)))
#define I1(p) (*((int8_t  *)(p)))
static uint16_t U2(uint8_t* p) { uint16_t u; memcpy(&u, p, 2); return u; }
static uint32_t U4(uint8_t* p) { uint32_t u; memcpy(&u, p, 4); return u; }

typedef struct {

    char typemeas[3];
    long long int utcTimeMillis;
    long long int TimeNanos;
    signed long long int FullBiasNanos;
    double BiasNanos;
    int TimeOffsetNanos;
    int State;
    int Svid;
    int ConstellationType;
    long long int ReceivedSvTimeNanos;
    double AccumulatedDeltaRange;
    double Cn0;
    double CarrierFrequencyHz;
    int ADRState;
    double PseudorangeRateMetersPerSecond;

}androidgnssmeas;

static double asc2dbl(int digits, uint8_t* input)
{
    double retVal = 0.0;
    for (int i = 0; i < digits; i++)
    {
        double tmp = (input[i] - 48);
        for (int j = 1; j < digits - i; j++)
            tmp *= 10.0;

        retVal += tmp;
    }
    return retVal;
}

static long asc2long(int digits, uint8_t* input)
{
    long retVal = 0;
    for (int i = 0; i < digits; i++)
    {
        long tmp = (input[i] - 48);
        for (int j = 1; j < digits - i; j++)
            tmp *= 10;

        retVal += tmp;
    }
    return retVal;
}

static double R8u(uint8_t* p)
{
    double retVal = 0;
    for (int i = 0; i < 8; i++)
        retVal += (p[i] * pow(16, i * 2));

    return retVal;
}

static double R8s(uint8_t* p)
{
    double fact = 1.0;
    double delta = 0.0;
    if ((p[7] & 128) == 128)
    {
        for (int i = 0; i < 8; i++)
            p[i] = 255 - p[i];

        fact = -1.0;
        delta = 1.0;
    }

    double retVal = 0;
    for (int i = 0; i < 8; i++)
        retVal += (p[i] * pow(16, i * 2));

    return (retVal + delta) * fact;
}

static int sync_gterAndroid(uint8_t* buff, uint8_t data)
{
    // code here to sync stream with start of next message
    buff[0] = buff[1]; buff[1] = data;
    return buff[0] == AGSYNC1 && buff[1] == AGSYNC2;


}

//LB: series of function needed to compute pseudorange and carrier-phase observation

time_t newDateTime(const int year, const int month, const int date, const int hrs, const int min, const int sec) {
	time_t time;
	struct tm tmStruct = { 0 };
	tmStruct.tm_mday = date;
	tmStruct.tm_mon = month - 1;
	tmStruct.tm_year = year - 1900;
	tmStruct.tm_hour = hrs;
	tmStruct.tm_min = min;
	tmStruct.tm_sec = sec;
	time = mktime(&tmStruct);
	if (time == -1) {
		printf("Data non supportata.");
		exit(1);
	}
	return time;
}

char* formatDateTime(const time_t mytime) {
	/*Used to printf date object*/
	char* dateTimeStr = malloc(20 * sizeof(char));
	struct tm date = *localtime(&mytime);
	sprintf(dateTimeStr, "%.2d/%.2d/%4d %.2d:%.2d:%.2d", date.tm_mday, date.tm_mon + 1, date.tm_year + 1900, date.tm_hour, date.tm_min, date.tm_sec);
	return dateTimeStr;
}

double check_week_crossover(double tRxSeconds, double tTxSeconds)
{
	/*
	Checks time propagation time for week crossover
		: param tRxSeconds : received time in seconds of week
		: param tTxSeconds : transmitted time in seconds of week
		: return : corrected propagation time
	*/
	int del_sec = 0;
	double tau = 0, rho_sec = 0;
	tau = tRxSeconds - tTxSeconds;
	if (tau > GPS_WEEKSEC / 2)
	{
		del_sec = round(tau / GPS_WEEKSEC) * GPS_WEEKSEC;
		rho_sec = tau - del_sec;
		if (rho_sec > 10) {
			tau = 0.0;
		}
		else {
			tau = rho_sec;
		}
	}
	return tau;
}

double glot_to_gpst(time_t gpst_current_epoch, double tod_seconds)
{
	/*
	 Converts GLOT to GPST
	:param gpst_current_epoch: Current epoch of the measurement in GPST
	:param tod_seconds: Time of days as number of seconds
	:return: Time of week in seconds
	*/

	// Get the GLONASS epoch given the current GPS time
	struct tm tmStruct, tmStructtod;
	double tod_sec_frac, tod_sec, tow_sec;
	time_t glo_epoch, glo_td, glo_tod;
	int day_of_week_sec;

	tod_sec_frac = modf(tod_seconds, &tod_sec);

	tmStruct = *localtime(&gpst_current_epoch);
	tmStruct.tm_hour += 3;
	tmStruct.tm_sec -= CURRENT_GPS_LEAP_SECOND;
	glo_epoch = mktime(&tmStruct);

	tmStruct = *localtime(&glo_epoch);
	tmStruct.tm_hour = 0;
	tmStruct.tm_min = 0;
	tmStruct.tm_sec = 0;
	tmStruct.tm_sec += tod_sec;
	glo_tod = mktime(&tmStruct); //LB: maybe this passage doent have sense

	//The day of week in seconds needs to reflect the time passed before the current day starts
	day_of_week_sec = tmStruct.tm_wday * DAYSEC;

	tow_sec = day_of_week_sec + tod_seconds - GLOT_TO_UTC + CURRENT_GPS_LEAP_SECOND;

	return tow_sec;

}

char get_constellation(androidgnssmeas gnssdata) {
	

	if (gnssdata.ConstellationType == 1) {
		return 'G';
	}
	else if (gnssdata.ConstellationType == 2) {
		return 'S';
	}
	else if (gnssdata.ConstellationType == 3) {
		return 'R';
	}
	else if (gnssdata.ConstellationType == 4) {
		return 'J';
	}
	else if (gnssdata.ConstellationType == 5) {

		return 'C';
	}
	else if (gnssdata.ConstellationType == 6) {

		return 'E';
	}
	else if (gnssdata.ConstellationType == 7) {

		return 'I';
	}
	else
		return 'A'; //unknown constellation

}

const void getSatID(androidgnssmeas gnssdata, char* satID) {

	if (gnssdata.Svid > 99)
	{
		int a = 0;
	}
		

	sprintf(satID, "%c%02d", get_constellation(gnssdata), gnssdata.Svid);

}

int get_rnx_band_from_freq(double frequency)
{
	double ifreq = frequency / (10.23E6);
	int iifreq = ifreq;

	if (ifreq >= 154) { //# QZSS L1 (154), GPS L1 (154), GAL E1 (154), and GLO L1 (156)
		return 0; //L1
	}
	else if (iifreq == 115) {//# QZSS L5 (115), GPS L5 (115), GAL E5 (115)
		//if (constellation[0] == 'E')
		//	return 1; //E5b gestita come seconda freq in RTKLIB (rtklib.h line 280)
		//else
		return 2; //L5
	}
	else if (iifreq == 152) { //BDS B1I (153)
		return 0; //1 sarebbe seconda freq mentre questa e la 1a freq del beidou 
	}
	else {
		printf("Invalid frequency detected\n");
		return -1;
	}

}

const void get_rnx_attr(int band, char constellation, int state, char* attr)
{
	
	//Make distinction between GAL E1Cand E1B code
	if (band == 0 && constellation == 'E') {
		if ((state & STATE_GAL_E1C_2ND_CODE_LOCK) == 0 && (state & STATE_GAL_E1B_PAGE_SYNC) != 0)
		{
			sprintf(attr, "1B");
		}else
			sprintf(attr, "1C");
	}
	else if (band == 0) {
		sprintf(attr, "1C");
	}
	else if (band == 2) {
		sprintf(attr, "5Q"); //oppure 5X... da capire!
	}
	else if (band == 0 && constellation == 'C') { //band ==0 e non ==1
		sprintf(attr, "2I");
	}
}

void get_obs_code(androidgnssmeas gnssdata, char* obscode)
{
	int band, freq;
	char constellation[2] = "A";
	char* attr = malloc(sizeof(char) * 3);
	//char obscode[10] = "C";
	constellation[0]=get_constellation(gnssdata);
	freq = gnssdata.CarrierFrequencyHz;
	band = get_rnx_band_from_freq(freq);
	get_rnx_attr(band, constellation[0], gnssdata.State,attr);
	sprintf(obscode, "%s%s", constellation, attr);
	free(attr);
}

double get_frequency(androidgnssmeas gnssdata)
{
	double freq;
	if (gnssdata.CarrierFrequencyHz == 0) //LB: check how to parse null values: not sure this case will ever happen
	{
		freq = 154 * 10.24E6;
	}
	else {
		freq = gnssdata.CarrierFrequencyHz;
	}
	return freq;
}

void check_trck_state(androidgnssmeas gnssdata, double* pseudorange)
{
	double freq = get_frequency(gnssdata);
	
	int freq_band = get_rnx_band_from_freq(freq);

	if (gnssdata.ConstellationType == 1 || gnssdata.ConstellationType == 2 || gnssdata.ConstellationType == 4 || gnssdata.ConstellationType == 5)
	{
		//if ((gnssdata.State & STATE_CODE_LOCK) == 0) {
			//printf("State %i, hase STATE CODE LOCK not valid\n", gnssdata.State);
			//*pseudorange = 0.0;
		//}
		if ((gnssdata.State & STATE_TOW_DECODED) == 0) {
			printf("State %i, has  STATE TOW DECODED not valid\n", gnssdata.State);
			*pseudorange = 0.0;
		}
		//else if ((gnssdata.State & STATE_MSEC_AMBIGUOUS) != 0) {
			//printf("State %i, has  STATE_MSEC_AMBIGUOUS not valid\n", gnssdata.State);
			//*pseudorange = 0.0;
		//}
		else {
			//printf("Valid trck state\n");
			*pseudorange = 1.0; //qualsiasi valore != 0;
		}
			
	}
	else if (gnssdata.ConstellationType == 3)
	{
		//if ((gnssdata.State & STATE_CODE_LOCK) == 0) {
			//printf("State %i, has STATE CODE LOCK not valid\n", gnssdata.State);
			//*pseudorange = 0.0;
		//}
		if ((gnssdata.State & STATE_GLO_TOD_DECODED) == 0) {
			printf("State %i, has STATE_GLO_TOD_DECODED not valid\n", gnssdata.State);
			*pseudorange = 0.0;
		}
		//else if ((gnssdata.State & STATE_MSEC_AMBIGUOUS) != 0) {
			//printf("State %i, has  STATE_MSEC_AMBIGUOUS not valid\n", gnssdata.State);
			//*pseudorange = 0.0;
		//}
		else {
			//printf("Valid trck state\n");
			*pseudorange = 1.0;
		}
			
	}
	else if (gnssdata.ConstellationType == 6)
	{
		if (freq_band == 1)
		{

			if ((gnssdata.State & STATE_GAL_E1C_2ND_CODE_LOCK) == 0) {
				//printf("State %i, has STATE_GAL_E1C_2ND_CODE_LOCK not valid --> Code 1B not to use\n", gnssdata.State);
				*pseudorange = 0.0;
			}
			else if ((gnssdata.State & STATE_TOW_DECODED) == 0) {
				printf("State %i, has  STATE TOW DECODED not valid\n", gnssdata.State);
				*pseudorange = 0.0;
				
			}else{
				//printf("Valid trck state\n");
				*pseudorange = 1.0;
			}

			//if ((gnssdata.State & STATE_GAL_E1BC_CODE_LOCK) == 0) {
			//	printf("State %i, has STATE GAL E1BC CODE LOCK not valid\n", gnssdata.State);
			//	//*pseudorange=0.0;
			//}
			//else if ((gnssdata.State & STATE_GAL_E1C_2ND_CODE_LOCK) == 0) //State value indicates presence of E1B code
			//{
			//	if ((gnssdata.State & STATE_TOW_DECODED) == 0) {
			//		printf("State %i, has  STATE TOW DECODED not valid\n", gnssdata.State);
			//		*pseudorange = 0.0;
			//	}
			//	else if ((gnssdata.State & STATE_MSEC_AMBIGUOUS) != 0) {
			//		printf("State %i, has  STATE_MSEC_AMBIGUOUS not valid\n", gnssdata.State);
			//		//*pseudorange = 0.0;
			//	}
			//	else {
			//		printf("Valid trck state\n");
			//		*pseudorange = 1.0;
			//	}
			//		
			//}
			//else //State value indicates presence of E1C code
			//{
			//	if ((gnssdata.State & STATE_GAL_E1C_2ND_CODE_LOCK) == 0)
			//		printf("State %i, has STATE_GAL_E1C_2ND_CODE_LOCK not valid\n", gnssdata.State);
			//	else if ((gnssdata.State & STATE_MSEC_AMBIGUOUS) != 0)
			//		printf("State %i, has  STATE_MSEC_AMBIGUOUS not valid\n", gnssdata.State);
			//	else
			//		printf("Valid trck state\n");
			//}
		}
		else if (freq_band == 5)
		{
			//if ((gnssdata.State & STATE_CODE_LOCK) == 0)
				//printf("State %i, has STATE CODE LOCK not valid\n", gnssdata.State);
			if ((gnssdata.State & STATE_TOW_DECODED) == 0) {
				printf("State %i, has STATE_TOW_DECODED not valid\n", gnssdata.State);
				*pseudorange = 0.0;
			}

			//else if ((gnssdata.State & STATE_MSEC_AMBIGUOUS) != 0)
				//printf("State %i, has  STATE_MSEC_AMBIGUOUS not valid\n", gnssdata.State);
			else {
				//printf("Valid trck state\n");
				*pseudorange = 1.0;
			}
				
		}

	}
	else
		printf("Constellation Type %i, is invalid or not implemented\n", gnssdata.ConstellationType);
}

double computePseudorange(androidgnssmeas gnssdata, float psdrgBias, int* gpsweek, double* gpssow)
{
	
	double psrange, local_est_GPS_time = 0, T_Rx_seconds = 0, T_Tx_seconds = 0, tau = 0, Tod_secs = 0;
	struct tm tmStruct;
	time_t gpst_epoch, gpstime;
	gpstime = newDateTime(1980, 01, 06, 00, 00, 00);

	//compute Receiver time
	*gpsweek = floor(-gnssdata.FullBiasNanos * NS_TO_S / GPS_WEEKSEC);
	local_est_GPS_time = gnssdata.TimeNanos - (gnssdata.FullBiasNanos + gnssdata.BiasNanos);

	*gpssow = local_est_GPS_time * NS_TO_S - *gpsweek * GPS_WEEKSEC;

	tmStruct = *localtime(&gpstime);
	tmStruct.tm_mday += *gpsweek * 7;
	tmStruct.tm_sec += *gpssow;
	gpst_epoch = mktime(&tmStruct); //LB: Nanoseconds not handled

	if (gpst_epoch == -1) {
		printf("Data non supportata.");
		exit(1);
	}

	T_Rx_seconds = *gpssow - gnssdata.TimeOffsetNanos * NS_TO_S;

	//compute satellite emission time

	//check trck status
	check_trck_state(gnssdata, &psrange);

	if (psrange == 0.0)
		return psrange;

	else {
		//split cases depending on different constellations
		if (gnssdata.ConstellationType == 2){
			printf("ERROR: Pseudorange computation not supported for SBAS\n");
			return -1;
			}
		else if (gnssdata.ConstellationType == 3){
			//GLONASS
			Tod_secs = gnssdata.ReceivedSvTimeNanos * NS_TO_S;
			T_Tx_seconds = glot_to_gpst(gpst_epoch, Tod_secs);
		}
		else if (gnssdata.ConstellationType == 5){
			//BEIDOU
			T_Tx_seconds = gnssdata.ReceivedSvTimeNanos * NS_TO_S + BDST_TO_GPST;

		}
		else if (gnssdata.ConstellationType == 1 || gnssdata.ConstellationType == 6){
			//GPS and GALILEO
			T_Tx_seconds = gnssdata.ReceivedSvTimeNanos * NS_TO_S;
		}
		else {
			printf("Case not implemented\n");
			psrange = 0.0;
			return psrange;
		}

		tau = check_week_crossover(T_Rx_seconds, T_Tx_seconds);
		psrange = tau * SPEED_OF_LIGHT;
		return psrange;
	}
}

double computeCarrierPhase(androidgnssmeas gnssdata) {

	double cphase, wavelength;
	wavelength = SPEED_OF_LIGHT / get_frequency(gnssdata);
	if ((gnssdata.ADRState & ADR_STATE_VALID) == 0) {
		//printf("ADR STATE not Valid --> cphase = 0.0 \n");
		cphase = 0.0;
		return cphase;
	}

	cphase = gnssdata.AccumulatedDeltaRange / wavelength;

	return cphase;
}

double computeDoppler(androidgnssmeas gnssdata)
{
	double doppler, wavelength;
	wavelength = SPEED_OF_LIGHT / get_frequency(gnssdata);
	doppler = -gnssdata.PseudorangeRateMetersPerSecond / wavelength;
	return doppler;
}

char* mystrsep(char** stringp, const char* delim)
{
	char* start = *stringp;
	char* p;

	p = (start != NULL) ? strpbrk(start, delim) : NULL;

	if (p == NULL)
	{
		*stringp = NULL;
	}
	else
	{
		*p = '\0';
		*stringp = p + 1;
	}

	return start;
}

int andcode2rtklibcode(char* andcode) {

	if ((andcode[1] == '1') & (andcode[2] == 'C'))
		return CODE_L1C;
	else if ((andcode[1] == '1') & (andcode[2] == 'B'))
		return CODE_L1B;
	else if ((andcode[1] == '5') & (andcode[2] == 'Q')) //oppure X da capire
		return CODE_L5Q;
	else if ((andcode[1] == '2') & (andcode[2] == 'I'))
		return CODE_L2I;
	else
		return CODE_NONE;
}
/*------------------------------------------------------------------------------
 * 函数名：decode_gterAndroid
 * 功能：解码Android GNSS原始数据消息，转换为RTKLIB观测数据结构
 * 参数：raw_t* raw 输入/输出，RTKLIB原始数据容器
 * 返回：int 1-解码成功，0-失败
 * 注：本函数处理CSV格式的Android GNSS观测数据，支持GPS/GLONASS/北斗/伽利略多系统
 *------------------------------------------------------------------------------*/
 	 long long my_atoll(const char *s)
	 {
	long long n = 0, sign = 1;
	while (*s == ' ' || *s == '\t') s++;       // 跳过空格和Tab
	if (*s == '-') { sign = -1; s++; }         // 处理负号
    else if (*s == '+') s++;                   // 处理正号
    while (*s >= '0' && *s <= '9')             // 逐个字符转数字
		n = n * 10 + (*s++ - '0');             // 核心转换逻辑（无溢出检查）
	return sign * n;                           // 返回结果
	}

static int decode_gterAndroid(raw_t* raw)
{
    // code to decode android message

	const char delimiters[] = ",";						// CSV字段分隔符
	char* running;										// 当前处理的缓冲区位置指针
	char* currstrval;									// 当前提取的字符串字段值	
	int ncolmeas = 30;									// 单条观测数据的总字段数（CSV列数）
	int nmeas;											// 当前时段包含的观测数据条数
	/* 为卫星标识符和观测码分配内存 */
	char* sat=malloc(sizeof(char)*5);					// 卫星ID缓冲区(如G01/R23)
	char* code= malloc(sizeof(char) * 4);				// 观测码缓冲区(如C1C/L5Q)
	float psdrgBias = 0;								// 伪距偏差校正值（当前未使用）
	/* 观测值计算变量 */
	double psdrange, cphase, doppler, sow;				// 伪距/载波相位/多普勒/周内秒
	int t, nobs = 0, week;
	//sat[0] = '\0';
	//code[0] = '\0';

	running = raw->buff;								// 指向原始数据缓冲区的起始位置

	//read the number of Raw meas sent for this epoch
		/*----------------------------------------------------------
	 * 步骤1：读取当前时段的观测数据条数
	 * CSV格式前两个字段示例："RAW,10" -> 表示后续有10条观测数据
	 *----------------------------------------------------------*/
/*  for (int i = 0; i < 2; i++) { */
/*  		currstrval = mystrsep(&running, delimiters);			// 分割字符串 */
/*  		if (i == 1)     */
/*  			nmeas = atoi(currstrval);							// 第二个字段为数据条数 */
/*  	} */
nmeas = 1;

	//read values in every Raw meas 
	 /* 解析30个字段到结构体 */

	androidgnssmeas andrawdata;
	for (int n = 0; n < nmeas; n++) {

		for (int j = 0; j < ncolmeas; j++) {
			currstrval = mystrsep(&running, delimiters);
			if (j == 0)
				strcpy(andrawdata.typemeas, currstrval);
			else if (j == 1)
				/* andrawdata.utcTimeMillis = my_atoll(currstrval); */
                sscanf(currstrval, "%lld", &andrawdata.utcTimeMillis);
			else if (j == 2)
				/* andrawdata.TimeNanos = my_atoll(currstrval); */
                sscanf(currstrval, "%lld", &andrawdata.TimeNanos);
			else if (j == 5)
				/* andrawdata.FullBiasNanos = my_atoll(currstrval); */
                sscanf(currstrval, "%lld", &andrawdata.FullBiasNanos);
			else if (j == 6)
				sscanf(currstrval, "%lf", &andrawdata.BiasNanos);
			else if (j == 11)
				andrawdata.Svid = atoi(currstrval);
			else if (j == 12)
				andrawdata.TimeOffsetNanos = atoi(currstrval);
			else if (j == 13)
				andrawdata.State = atoi(currstrval);
			else if (j == 14)
				/* andrawdata.ReceivedSvTimeNanos = my_atoll(currstrval); */
                sscanf(currstrval, "%lld", &andrawdata.ReceivedSvTimeNanos);
			else if (j == 16)
				sscanf(currstrval, "%lf", &andrawdata.Cn0);
			else if (j == 17)
				sscanf(currstrval, "%lf", &andrawdata.PseudorangeRateMetersPerSecond);
			else if (j == 19)
				andrawdata.ADRState = atoi(currstrval);
			else if (j == 20)
				sscanf(currstrval, "%lf", &andrawdata.AccumulatedDeltaRange);
			else if (j == 22)
				sscanf(currstrval, "%lf", &andrawdata.CarrierFrequencyHz);
			else if (j == 28)
				andrawdata.ConstellationType = atoi(currstrval);
		}

		/*controlli su validita data pntpos.c line 99, rtkpos.c line 855
		valori devono essere !=0  */
		/*----------------------------------------------------------
		* 步骤3：生成卫星标识符和观测码
		* 示例：GPS卫星ID=1 -> G01，北斗B1I信号 -> B1I
		*----------------------------------------------------------*/

		getSatID(andrawdata,sat);											 // 生成卫星ID(如G01)
		int sn = satid2no(sat);												// 转换为RTKLIB内部卫星编号
		get_obs_code(andrawdata,code);										// 生成RINEX观测码(如C1C)
		int f = get_rnx_band_from_freq(andrawdata.CarrierFrequencyHz);
		/*----------------------------------------------------------
		 * 步骤4：计算关键观测值
		 * 包含伪距/载波相位/多普勒频移
		 *----------------------------------------------------------*/
		psdrange = computePseudorange(andrawdata, psdrgBias,&week,&sow);
		cphase = computeCarrierPhase(andrawdata);
		doppler = computeDoppler(andrawdata);

		//fill rtklib obs structure

		/*----------------------------------------------------------
		 * 步骤5：填充RTKLIB观测数据结构
		 * 将计算结果写入raw->obs.data数组
		 *----------------------------------------------------------*/

		raw->time=gpst2time(week, sow);
        nobs = raw->nobs;
        if (raw->newepoch == 1 && nobs >= 1) {
            raw->obs.data[0] = raw->obs.data[nobs-1];
            nobs = 1;
            raw->newepoch = 0;
        }
        
		for (t = 0; t < nobs; t++)
			if (raw->obs.data[t].sat == sn && raw->obs.data[t].time.time == raw->time.time)
				break;

		raw->obs.data[t].sat = (short)sn;
		raw->obs.data[t].P[f] = psdrange;
		raw->obs.data[t].SNR[f] = andrawdata.Cn0;
		raw->obs.data[t].LLI[f] = ((andrawdata.ADRState > 2) ? 1 : 0); // improve this! rtklib.h line 483
		raw->obs.data[t].code[f] = andcode2rtklibcode(code); // improve this! rtklib.h line 287
		raw->obs.data[t].L[f] = cphase;
		raw->obs.data[t].D[f] = doppler;
		raw->obs.data[t].time.time = raw->time.time;
		raw->obs.data[t].time.sec = raw->time.sec;

		if (t >= nobs)
			nobs++;

	}
	/*----------------------------------------------------------
	* 步骤6：清理资源并返回
	*----------------------------------------------------------*/
	free(sat);
	free(code);
	/* raw->obs.n = nobs> 0 ? nobs - 1 : 0; */
    /* raw->obs.n = nobs> 0 ? nobs : 0; */
	/* return 1; */
    raw->nobs = nobs;
    if (nobs >= 2) { /* new epoch found */
        if (raw->obs.data[nobs-1].time.time != raw->obs.data[nobs-2].time.time ) {
            raw->newepoch = 1;
            raw->obs.n = nobs> 0 ? nobs - 1 : 0;
            return 1;
        }
    }
    raw->obs.n = 0;
    return 0;
}
/*------------------------------------------------------------------------------
 * 函数名：input_gterAndroid
 * 功能：接收并处理来自Android设备的GNSS原始数据流
 * 参数：
 *   - raw_t* raw : RTKLIB原始数据容器（输入/输出）
 *   - uint8_t data : 单字节输入数据
 * 返回：
 *   - 1 : 成功接收完整消息并解码
 *   - 0 : 数据接收中/不完整
 *   - -1 : 错误（当前未完全实现）
 * 注：本函数实现流式数据接收，支持帧同步和消息完整性检查
 *------------------------------------------------------------------------------*/
extern int input_gterAndroid(raw_t* raw, uint8_t data)
{
    trace(5, "input_gterAndroid: data=%02x\n", data);

    /* synchronize frame */
    if (raw->nbyte == 0) {
        if (!sync_gterAndroid(raw->buff, data)) return 0;
        raw->nbyte = 2;
        return 0;
    }
    raw->buff[raw->nbyte++] = data;

    //TODO:check on possible corrupted message?
    //if (raw->nbyte == 4) {
    //    if ((raw->len = U2(&raw->buff[2])) > MAXRAWLEN) { // warning: modify this
    //        trace(2, "ay length error: len=%d\n", raw->len);
    //        raw->nbyte = 0;
    //        return -1;
    //    }
    //}
    //if (raw->nbyte < 4 || raw->nbyte < raw->len) return 0;
    //raw->nbyte = 0;

    if (raw->buff[raw->nbyte - 1] != '\n')
        return 0;
    //else if (raw->nbyte == 570 & raw->buff[568] == 'b') {

        //raw->nbyte = 0;
        //return -1;
    //}
    raw->nbyte = 0;
    /* decode ublox raw message */
    return decode_gterAndroid(raw);
}