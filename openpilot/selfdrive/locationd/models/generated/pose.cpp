#include "pose.h"

namespace {
#define DIM 18
#define EDIM 18
#define MEDIM 18
typedef void (*Hfun)(double *, double *, double *);
const static double MAHA_THRESH_4 = 7.814727903251177;
const static double MAHA_THRESH_10 = 7.814727903251177;
const static double MAHA_THRESH_13 = 7.814727903251177;
const static double MAHA_THRESH_14 = 7.814727903251177;

/******************************************************************************
 *                      Code generated with SymPy 1.14.0                      *
 *                                                                            *
 *              See http://www.sympy.org/ for more information.               *
 *                                                                            *
 *                         This file is part of 'ekf'                         *
 ******************************************************************************/
void err_fun(double *nom_x, double *delta_x, double *out_8473717441464489562) {
   out_8473717441464489562[0] = delta_x[0] + nom_x[0];
   out_8473717441464489562[1] = delta_x[1] + nom_x[1];
   out_8473717441464489562[2] = delta_x[2] + nom_x[2];
   out_8473717441464489562[3] = delta_x[3] + nom_x[3];
   out_8473717441464489562[4] = delta_x[4] + nom_x[4];
   out_8473717441464489562[5] = delta_x[5] + nom_x[5];
   out_8473717441464489562[6] = delta_x[6] + nom_x[6];
   out_8473717441464489562[7] = delta_x[7] + nom_x[7];
   out_8473717441464489562[8] = delta_x[8] + nom_x[8];
   out_8473717441464489562[9] = delta_x[9] + nom_x[9];
   out_8473717441464489562[10] = delta_x[10] + nom_x[10];
   out_8473717441464489562[11] = delta_x[11] + nom_x[11];
   out_8473717441464489562[12] = delta_x[12] + nom_x[12];
   out_8473717441464489562[13] = delta_x[13] + nom_x[13];
   out_8473717441464489562[14] = delta_x[14] + nom_x[14];
   out_8473717441464489562[15] = delta_x[15] + nom_x[15];
   out_8473717441464489562[16] = delta_x[16] + nom_x[16];
   out_8473717441464489562[17] = delta_x[17] + nom_x[17];
}
void inv_err_fun(double *nom_x, double *true_x, double *out_2292492001142962830) {
   out_2292492001142962830[0] = -nom_x[0] + true_x[0];
   out_2292492001142962830[1] = -nom_x[1] + true_x[1];
   out_2292492001142962830[2] = -nom_x[2] + true_x[2];
   out_2292492001142962830[3] = -nom_x[3] + true_x[3];
   out_2292492001142962830[4] = -nom_x[4] + true_x[4];
   out_2292492001142962830[5] = -nom_x[5] + true_x[5];
   out_2292492001142962830[6] = -nom_x[6] + true_x[6];
   out_2292492001142962830[7] = -nom_x[7] + true_x[7];
   out_2292492001142962830[8] = -nom_x[8] + true_x[8];
   out_2292492001142962830[9] = -nom_x[9] + true_x[9];
   out_2292492001142962830[10] = -nom_x[10] + true_x[10];
   out_2292492001142962830[11] = -nom_x[11] + true_x[11];
   out_2292492001142962830[12] = -nom_x[12] + true_x[12];
   out_2292492001142962830[13] = -nom_x[13] + true_x[13];
   out_2292492001142962830[14] = -nom_x[14] + true_x[14];
   out_2292492001142962830[15] = -nom_x[15] + true_x[15];
   out_2292492001142962830[16] = -nom_x[16] + true_x[16];
   out_2292492001142962830[17] = -nom_x[17] + true_x[17];
}
void H_mod_fun(double *state, double *out_4057829510229437954) {
   out_4057829510229437954[0] = 1.0;
   out_4057829510229437954[1] = 0.0;
   out_4057829510229437954[2] = 0.0;
   out_4057829510229437954[3] = 0.0;
   out_4057829510229437954[4] = 0.0;
   out_4057829510229437954[5] = 0.0;
   out_4057829510229437954[6] = 0.0;
   out_4057829510229437954[7] = 0.0;
   out_4057829510229437954[8] = 0.0;
   out_4057829510229437954[9] = 0.0;
   out_4057829510229437954[10] = 0.0;
   out_4057829510229437954[11] = 0.0;
   out_4057829510229437954[12] = 0.0;
   out_4057829510229437954[13] = 0.0;
   out_4057829510229437954[14] = 0.0;
   out_4057829510229437954[15] = 0.0;
   out_4057829510229437954[16] = 0.0;
   out_4057829510229437954[17] = 0.0;
   out_4057829510229437954[18] = 0.0;
   out_4057829510229437954[19] = 1.0;
   out_4057829510229437954[20] = 0.0;
   out_4057829510229437954[21] = 0.0;
   out_4057829510229437954[22] = 0.0;
   out_4057829510229437954[23] = 0.0;
   out_4057829510229437954[24] = 0.0;
   out_4057829510229437954[25] = 0.0;
   out_4057829510229437954[26] = 0.0;
   out_4057829510229437954[27] = 0.0;
   out_4057829510229437954[28] = 0.0;
   out_4057829510229437954[29] = 0.0;
   out_4057829510229437954[30] = 0.0;
   out_4057829510229437954[31] = 0.0;
   out_4057829510229437954[32] = 0.0;
   out_4057829510229437954[33] = 0.0;
   out_4057829510229437954[34] = 0.0;
   out_4057829510229437954[35] = 0.0;
   out_4057829510229437954[36] = 0.0;
   out_4057829510229437954[37] = 0.0;
   out_4057829510229437954[38] = 1.0;
   out_4057829510229437954[39] = 0.0;
   out_4057829510229437954[40] = 0.0;
   out_4057829510229437954[41] = 0.0;
   out_4057829510229437954[42] = 0.0;
   out_4057829510229437954[43] = 0.0;
   out_4057829510229437954[44] = 0.0;
   out_4057829510229437954[45] = 0.0;
   out_4057829510229437954[46] = 0.0;
   out_4057829510229437954[47] = 0.0;
   out_4057829510229437954[48] = 0.0;
   out_4057829510229437954[49] = 0.0;
   out_4057829510229437954[50] = 0.0;
   out_4057829510229437954[51] = 0.0;
   out_4057829510229437954[52] = 0.0;
   out_4057829510229437954[53] = 0.0;
   out_4057829510229437954[54] = 0.0;
   out_4057829510229437954[55] = 0.0;
   out_4057829510229437954[56] = 0.0;
   out_4057829510229437954[57] = 1.0;
   out_4057829510229437954[58] = 0.0;
   out_4057829510229437954[59] = 0.0;
   out_4057829510229437954[60] = 0.0;
   out_4057829510229437954[61] = 0.0;
   out_4057829510229437954[62] = 0.0;
   out_4057829510229437954[63] = 0.0;
   out_4057829510229437954[64] = 0.0;
   out_4057829510229437954[65] = 0.0;
   out_4057829510229437954[66] = 0.0;
   out_4057829510229437954[67] = 0.0;
   out_4057829510229437954[68] = 0.0;
   out_4057829510229437954[69] = 0.0;
   out_4057829510229437954[70] = 0.0;
   out_4057829510229437954[71] = 0.0;
   out_4057829510229437954[72] = 0.0;
   out_4057829510229437954[73] = 0.0;
   out_4057829510229437954[74] = 0.0;
   out_4057829510229437954[75] = 0.0;
   out_4057829510229437954[76] = 1.0;
   out_4057829510229437954[77] = 0.0;
   out_4057829510229437954[78] = 0.0;
   out_4057829510229437954[79] = 0.0;
   out_4057829510229437954[80] = 0.0;
   out_4057829510229437954[81] = 0.0;
   out_4057829510229437954[82] = 0.0;
   out_4057829510229437954[83] = 0.0;
   out_4057829510229437954[84] = 0.0;
   out_4057829510229437954[85] = 0.0;
   out_4057829510229437954[86] = 0.0;
   out_4057829510229437954[87] = 0.0;
   out_4057829510229437954[88] = 0.0;
   out_4057829510229437954[89] = 0.0;
   out_4057829510229437954[90] = 0.0;
   out_4057829510229437954[91] = 0.0;
   out_4057829510229437954[92] = 0.0;
   out_4057829510229437954[93] = 0.0;
   out_4057829510229437954[94] = 0.0;
   out_4057829510229437954[95] = 1.0;
   out_4057829510229437954[96] = 0.0;
   out_4057829510229437954[97] = 0.0;
   out_4057829510229437954[98] = 0.0;
   out_4057829510229437954[99] = 0.0;
   out_4057829510229437954[100] = 0.0;
   out_4057829510229437954[101] = 0.0;
   out_4057829510229437954[102] = 0.0;
   out_4057829510229437954[103] = 0.0;
   out_4057829510229437954[104] = 0.0;
   out_4057829510229437954[105] = 0.0;
   out_4057829510229437954[106] = 0.0;
   out_4057829510229437954[107] = 0.0;
   out_4057829510229437954[108] = 0.0;
   out_4057829510229437954[109] = 0.0;
   out_4057829510229437954[110] = 0.0;
   out_4057829510229437954[111] = 0.0;
   out_4057829510229437954[112] = 0.0;
   out_4057829510229437954[113] = 0.0;
   out_4057829510229437954[114] = 1.0;
   out_4057829510229437954[115] = 0.0;
   out_4057829510229437954[116] = 0.0;
   out_4057829510229437954[117] = 0.0;
   out_4057829510229437954[118] = 0.0;
   out_4057829510229437954[119] = 0.0;
   out_4057829510229437954[120] = 0.0;
   out_4057829510229437954[121] = 0.0;
   out_4057829510229437954[122] = 0.0;
   out_4057829510229437954[123] = 0.0;
   out_4057829510229437954[124] = 0.0;
   out_4057829510229437954[125] = 0.0;
   out_4057829510229437954[126] = 0.0;
   out_4057829510229437954[127] = 0.0;
   out_4057829510229437954[128] = 0.0;
   out_4057829510229437954[129] = 0.0;
   out_4057829510229437954[130] = 0.0;
   out_4057829510229437954[131] = 0.0;
   out_4057829510229437954[132] = 0.0;
   out_4057829510229437954[133] = 1.0;
   out_4057829510229437954[134] = 0.0;
   out_4057829510229437954[135] = 0.0;
   out_4057829510229437954[136] = 0.0;
   out_4057829510229437954[137] = 0.0;
   out_4057829510229437954[138] = 0.0;
   out_4057829510229437954[139] = 0.0;
   out_4057829510229437954[140] = 0.0;
   out_4057829510229437954[141] = 0.0;
   out_4057829510229437954[142] = 0.0;
   out_4057829510229437954[143] = 0.0;
   out_4057829510229437954[144] = 0.0;
   out_4057829510229437954[145] = 0.0;
   out_4057829510229437954[146] = 0.0;
   out_4057829510229437954[147] = 0.0;
   out_4057829510229437954[148] = 0.0;
   out_4057829510229437954[149] = 0.0;
   out_4057829510229437954[150] = 0.0;
   out_4057829510229437954[151] = 0.0;
   out_4057829510229437954[152] = 1.0;
   out_4057829510229437954[153] = 0.0;
   out_4057829510229437954[154] = 0.0;
   out_4057829510229437954[155] = 0.0;
   out_4057829510229437954[156] = 0.0;
   out_4057829510229437954[157] = 0.0;
   out_4057829510229437954[158] = 0.0;
   out_4057829510229437954[159] = 0.0;
   out_4057829510229437954[160] = 0.0;
   out_4057829510229437954[161] = 0.0;
   out_4057829510229437954[162] = 0.0;
   out_4057829510229437954[163] = 0.0;
   out_4057829510229437954[164] = 0.0;
   out_4057829510229437954[165] = 0.0;
   out_4057829510229437954[166] = 0.0;
   out_4057829510229437954[167] = 0.0;
   out_4057829510229437954[168] = 0.0;
   out_4057829510229437954[169] = 0.0;
   out_4057829510229437954[170] = 0.0;
   out_4057829510229437954[171] = 1.0;
   out_4057829510229437954[172] = 0.0;
   out_4057829510229437954[173] = 0.0;
   out_4057829510229437954[174] = 0.0;
   out_4057829510229437954[175] = 0.0;
   out_4057829510229437954[176] = 0.0;
   out_4057829510229437954[177] = 0.0;
   out_4057829510229437954[178] = 0.0;
   out_4057829510229437954[179] = 0.0;
   out_4057829510229437954[180] = 0.0;
   out_4057829510229437954[181] = 0.0;
   out_4057829510229437954[182] = 0.0;
   out_4057829510229437954[183] = 0.0;
   out_4057829510229437954[184] = 0.0;
   out_4057829510229437954[185] = 0.0;
   out_4057829510229437954[186] = 0.0;
   out_4057829510229437954[187] = 0.0;
   out_4057829510229437954[188] = 0.0;
   out_4057829510229437954[189] = 0.0;
   out_4057829510229437954[190] = 1.0;
   out_4057829510229437954[191] = 0.0;
   out_4057829510229437954[192] = 0.0;
   out_4057829510229437954[193] = 0.0;
   out_4057829510229437954[194] = 0.0;
   out_4057829510229437954[195] = 0.0;
   out_4057829510229437954[196] = 0.0;
   out_4057829510229437954[197] = 0.0;
   out_4057829510229437954[198] = 0.0;
   out_4057829510229437954[199] = 0.0;
   out_4057829510229437954[200] = 0.0;
   out_4057829510229437954[201] = 0.0;
   out_4057829510229437954[202] = 0.0;
   out_4057829510229437954[203] = 0.0;
   out_4057829510229437954[204] = 0.0;
   out_4057829510229437954[205] = 0.0;
   out_4057829510229437954[206] = 0.0;
   out_4057829510229437954[207] = 0.0;
   out_4057829510229437954[208] = 0.0;
   out_4057829510229437954[209] = 1.0;
   out_4057829510229437954[210] = 0.0;
   out_4057829510229437954[211] = 0.0;
   out_4057829510229437954[212] = 0.0;
   out_4057829510229437954[213] = 0.0;
   out_4057829510229437954[214] = 0.0;
   out_4057829510229437954[215] = 0.0;
   out_4057829510229437954[216] = 0.0;
   out_4057829510229437954[217] = 0.0;
   out_4057829510229437954[218] = 0.0;
   out_4057829510229437954[219] = 0.0;
   out_4057829510229437954[220] = 0.0;
   out_4057829510229437954[221] = 0.0;
   out_4057829510229437954[222] = 0.0;
   out_4057829510229437954[223] = 0.0;
   out_4057829510229437954[224] = 0.0;
   out_4057829510229437954[225] = 0.0;
   out_4057829510229437954[226] = 0.0;
   out_4057829510229437954[227] = 0.0;
   out_4057829510229437954[228] = 1.0;
   out_4057829510229437954[229] = 0.0;
   out_4057829510229437954[230] = 0.0;
   out_4057829510229437954[231] = 0.0;
   out_4057829510229437954[232] = 0.0;
   out_4057829510229437954[233] = 0.0;
   out_4057829510229437954[234] = 0.0;
   out_4057829510229437954[235] = 0.0;
   out_4057829510229437954[236] = 0.0;
   out_4057829510229437954[237] = 0.0;
   out_4057829510229437954[238] = 0.0;
   out_4057829510229437954[239] = 0.0;
   out_4057829510229437954[240] = 0.0;
   out_4057829510229437954[241] = 0.0;
   out_4057829510229437954[242] = 0.0;
   out_4057829510229437954[243] = 0.0;
   out_4057829510229437954[244] = 0.0;
   out_4057829510229437954[245] = 0.0;
   out_4057829510229437954[246] = 0.0;
   out_4057829510229437954[247] = 1.0;
   out_4057829510229437954[248] = 0.0;
   out_4057829510229437954[249] = 0.0;
   out_4057829510229437954[250] = 0.0;
   out_4057829510229437954[251] = 0.0;
   out_4057829510229437954[252] = 0.0;
   out_4057829510229437954[253] = 0.0;
   out_4057829510229437954[254] = 0.0;
   out_4057829510229437954[255] = 0.0;
   out_4057829510229437954[256] = 0.0;
   out_4057829510229437954[257] = 0.0;
   out_4057829510229437954[258] = 0.0;
   out_4057829510229437954[259] = 0.0;
   out_4057829510229437954[260] = 0.0;
   out_4057829510229437954[261] = 0.0;
   out_4057829510229437954[262] = 0.0;
   out_4057829510229437954[263] = 0.0;
   out_4057829510229437954[264] = 0.0;
   out_4057829510229437954[265] = 0.0;
   out_4057829510229437954[266] = 1.0;
   out_4057829510229437954[267] = 0.0;
   out_4057829510229437954[268] = 0.0;
   out_4057829510229437954[269] = 0.0;
   out_4057829510229437954[270] = 0.0;
   out_4057829510229437954[271] = 0.0;
   out_4057829510229437954[272] = 0.0;
   out_4057829510229437954[273] = 0.0;
   out_4057829510229437954[274] = 0.0;
   out_4057829510229437954[275] = 0.0;
   out_4057829510229437954[276] = 0.0;
   out_4057829510229437954[277] = 0.0;
   out_4057829510229437954[278] = 0.0;
   out_4057829510229437954[279] = 0.0;
   out_4057829510229437954[280] = 0.0;
   out_4057829510229437954[281] = 0.0;
   out_4057829510229437954[282] = 0.0;
   out_4057829510229437954[283] = 0.0;
   out_4057829510229437954[284] = 0.0;
   out_4057829510229437954[285] = 1.0;
   out_4057829510229437954[286] = 0.0;
   out_4057829510229437954[287] = 0.0;
   out_4057829510229437954[288] = 0.0;
   out_4057829510229437954[289] = 0.0;
   out_4057829510229437954[290] = 0.0;
   out_4057829510229437954[291] = 0.0;
   out_4057829510229437954[292] = 0.0;
   out_4057829510229437954[293] = 0.0;
   out_4057829510229437954[294] = 0.0;
   out_4057829510229437954[295] = 0.0;
   out_4057829510229437954[296] = 0.0;
   out_4057829510229437954[297] = 0.0;
   out_4057829510229437954[298] = 0.0;
   out_4057829510229437954[299] = 0.0;
   out_4057829510229437954[300] = 0.0;
   out_4057829510229437954[301] = 0.0;
   out_4057829510229437954[302] = 0.0;
   out_4057829510229437954[303] = 0.0;
   out_4057829510229437954[304] = 1.0;
   out_4057829510229437954[305] = 0.0;
   out_4057829510229437954[306] = 0.0;
   out_4057829510229437954[307] = 0.0;
   out_4057829510229437954[308] = 0.0;
   out_4057829510229437954[309] = 0.0;
   out_4057829510229437954[310] = 0.0;
   out_4057829510229437954[311] = 0.0;
   out_4057829510229437954[312] = 0.0;
   out_4057829510229437954[313] = 0.0;
   out_4057829510229437954[314] = 0.0;
   out_4057829510229437954[315] = 0.0;
   out_4057829510229437954[316] = 0.0;
   out_4057829510229437954[317] = 0.0;
   out_4057829510229437954[318] = 0.0;
   out_4057829510229437954[319] = 0.0;
   out_4057829510229437954[320] = 0.0;
   out_4057829510229437954[321] = 0.0;
   out_4057829510229437954[322] = 0.0;
   out_4057829510229437954[323] = 1.0;
}
void f_fun(double *state, double dt, double *out_1487214538644814235) {
   out_1487214538644814235[0] = atan2((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), -(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]));
   out_1487214538644814235[1] = asin(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]));
   out_1487214538644814235[2] = atan2(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), -(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]));
   out_1487214538644814235[3] = dt*state[12] + state[3];
   out_1487214538644814235[4] = dt*state[13] + state[4];
   out_1487214538644814235[5] = dt*state[14] + state[5];
   out_1487214538644814235[6] = state[6];
   out_1487214538644814235[7] = state[7];
   out_1487214538644814235[8] = state[8];
   out_1487214538644814235[9] = state[9];
   out_1487214538644814235[10] = state[10];
   out_1487214538644814235[11] = state[11];
   out_1487214538644814235[12] = state[12];
   out_1487214538644814235[13] = state[13];
   out_1487214538644814235[14] = state[14];
   out_1487214538644814235[15] = state[15];
   out_1487214538644814235[16] = state[16];
   out_1487214538644814235[17] = state[17];
}
void F_fun(double *state, double dt, double *out_6831228898308931743) {
   out_6831228898308931743[0] = ((-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*cos(state[0])*cos(state[1]) - sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*cos(state[0])*cos(state[1]) - sin(dt*state[6])*sin(state[0])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_6831228898308931743[1] = ((-sin(dt*state[6])*sin(dt*state[8]) - sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*cos(state[1]) - (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*sin(state[1]) - sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(state[0]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*sin(state[1]) + (-sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) + sin(dt*state[8])*cos(dt*state[6]))*cos(state[1]) - sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(state[0]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_6831228898308931743[2] = 0;
   out_6831228898308931743[3] = 0;
   out_6831228898308931743[4] = 0;
   out_6831228898308931743[5] = 0;
   out_6831228898308931743[6] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(dt*cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) - dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_6831228898308931743[7] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*sin(dt*state[7])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[6])*sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) - dt*sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[7])*cos(dt*state[6])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[8])*sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]) - dt*sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_6831228898308931743[8] = ((dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((dt*sin(dt*state[6])*sin(dt*state[8]) + dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_6831228898308931743[9] = 0;
   out_6831228898308931743[10] = 0;
   out_6831228898308931743[11] = 0;
   out_6831228898308931743[12] = 0;
   out_6831228898308931743[13] = 0;
   out_6831228898308931743[14] = 0;
   out_6831228898308931743[15] = 0;
   out_6831228898308931743[16] = 0;
   out_6831228898308931743[17] = 0;
   out_6831228898308931743[18] = (-sin(dt*state[7])*sin(state[0])*cos(state[1]) - sin(dt*state[8])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_6831228898308931743[19] = (-sin(dt*state[7])*sin(state[1])*cos(state[0]) + sin(dt*state[8])*sin(state[0])*sin(state[1])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_6831228898308931743[20] = 0;
   out_6831228898308931743[21] = 0;
   out_6831228898308931743[22] = 0;
   out_6831228898308931743[23] = 0;
   out_6831228898308931743[24] = 0;
   out_6831228898308931743[25] = (dt*sin(dt*state[7])*sin(dt*state[8])*sin(state[0])*cos(state[1]) - dt*sin(dt*state[7])*sin(state[1])*cos(dt*state[8]) + dt*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_6831228898308931743[26] = (-dt*sin(dt*state[8])*sin(state[1])*cos(dt*state[7]) - dt*sin(state[0])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_6831228898308931743[27] = 0;
   out_6831228898308931743[28] = 0;
   out_6831228898308931743[29] = 0;
   out_6831228898308931743[30] = 0;
   out_6831228898308931743[31] = 0;
   out_6831228898308931743[32] = 0;
   out_6831228898308931743[33] = 0;
   out_6831228898308931743[34] = 0;
   out_6831228898308931743[35] = 0;
   out_6831228898308931743[36] = ((sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_6831228898308931743[37] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-sin(dt*state[7])*sin(state[2])*cos(state[0])*cos(state[1]) + sin(dt*state[8])*sin(state[0])*sin(state[2])*cos(dt*state[7])*cos(state[1]) - sin(state[1])*sin(state[2])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(-sin(dt*state[7])*cos(state[0])*cos(state[1])*cos(state[2]) + sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1])*cos(state[2]) - sin(state[1])*cos(dt*state[7])*cos(dt*state[8])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_6831228898308931743[38] = ((-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (-sin(state[0])*sin(state[1])*sin(state[2]) - cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_6831228898308931743[39] = 0;
   out_6831228898308931743[40] = 0;
   out_6831228898308931743[41] = 0;
   out_6831228898308931743[42] = 0;
   out_6831228898308931743[43] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(dt*(sin(state[0])*cos(state[2]) - sin(state[1])*sin(state[2])*cos(state[0]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*sin(state[2])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(dt*(-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_6831228898308931743[44] = (dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*sin(state[2])*cos(dt*state[7])*cos(state[1]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + (dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[7])*cos(state[1])*cos(state[2]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_6831228898308931743[45] = 0;
   out_6831228898308931743[46] = 0;
   out_6831228898308931743[47] = 0;
   out_6831228898308931743[48] = 0;
   out_6831228898308931743[49] = 0;
   out_6831228898308931743[50] = 0;
   out_6831228898308931743[51] = 0;
   out_6831228898308931743[52] = 0;
   out_6831228898308931743[53] = 0;
   out_6831228898308931743[54] = 0;
   out_6831228898308931743[55] = 0;
   out_6831228898308931743[56] = 0;
   out_6831228898308931743[57] = 1;
   out_6831228898308931743[58] = 0;
   out_6831228898308931743[59] = 0;
   out_6831228898308931743[60] = 0;
   out_6831228898308931743[61] = 0;
   out_6831228898308931743[62] = 0;
   out_6831228898308931743[63] = 0;
   out_6831228898308931743[64] = 0;
   out_6831228898308931743[65] = 0;
   out_6831228898308931743[66] = dt;
   out_6831228898308931743[67] = 0;
   out_6831228898308931743[68] = 0;
   out_6831228898308931743[69] = 0;
   out_6831228898308931743[70] = 0;
   out_6831228898308931743[71] = 0;
   out_6831228898308931743[72] = 0;
   out_6831228898308931743[73] = 0;
   out_6831228898308931743[74] = 0;
   out_6831228898308931743[75] = 0;
   out_6831228898308931743[76] = 1;
   out_6831228898308931743[77] = 0;
   out_6831228898308931743[78] = 0;
   out_6831228898308931743[79] = 0;
   out_6831228898308931743[80] = 0;
   out_6831228898308931743[81] = 0;
   out_6831228898308931743[82] = 0;
   out_6831228898308931743[83] = 0;
   out_6831228898308931743[84] = 0;
   out_6831228898308931743[85] = dt;
   out_6831228898308931743[86] = 0;
   out_6831228898308931743[87] = 0;
   out_6831228898308931743[88] = 0;
   out_6831228898308931743[89] = 0;
   out_6831228898308931743[90] = 0;
   out_6831228898308931743[91] = 0;
   out_6831228898308931743[92] = 0;
   out_6831228898308931743[93] = 0;
   out_6831228898308931743[94] = 0;
   out_6831228898308931743[95] = 1;
   out_6831228898308931743[96] = 0;
   out_6831228898308931743[97] = 0;
   out_6831228898308931743[98] = 0;
   out_6831228898308931743[99] = 0;
   out_6831228898308931743[100] = 0;
   out_6831228898308931743[101] = 0;
   out_6831228898308931743[102] = 0;
   out_6831228898308931743[103] = 0;
   out_6831228898308931743[104] = dt;
   out_6831228898308931743[105] = 0;
   out_6831228898308931743[106] = 0;
   out_6831228898308931743[107] = 0;
   out_6831228898308931743[108] = 0;
   out_6831228898308931743[109] = 0;
   out_6831228898308931743[110] = 0;
   out_6831228898308931743[111] = 0;
   out_6831228898308931743[112] = 0;
   out_6831228898308931743[113] = 0;
   out_6831228898308931743[114] = 1;
   out_6831228898308931743[115] = 0;
   out_6831228898308931743[116] = 0;
   out_6831228898308931743[117] = 0;
   out_6831228898308931743[118] = 0;
   out_6831228898308931743[119] = 0;
   out_6831228898308931743[120] = 0;
   out_6831228898308931743[121] = 0;
   out_6831228898308931743[122] = 0;
   out_6831228898308931743[123] = 0;
   out_6831228898308931743[124] = 0;
   out_6831228898308931743[125] = 0;
   out_6831228898308931743[126] = 0;
   out_6831228898308931743[127] = 0;
   out_6831228898308931743[128] = 0;
   out_6831228898308931743[129] = 0;
   out_6831228898308931743[130] = 0;
   out_6831228898308931743[131] = 0;
   out_6831228898308931743[132] = 0;
   out_6831228898308931743[133] = 1;
   out_6831228898308931743[134] = 0;
   out_6831228898308931743[135] = 0;
   out_6831228898308931743[136] = 0;
   out_6831228898308931743[137] = 0;
   out_6831228898308931743[138] = 0;
   out_6831228898308931743[139] = 0;
   out_6831228898308931743[140] = 0;
   out_6831228898308931743[141] = 0;
   out_6831228898308931743[142] = 0;
   out_6831228898308931743[143] = 0;
   out_6831228898308931743[144] = 0;
   out_6831228898308931743[145] = 0;
   out_6831228898308931743[146] = 0;
   out_6831228898308931743[147] = 0;
   out_6831228898308931743[148] = 0;
   out_6831228898308931743[149] = 0;
   out_6831228898308931743[150] = 0;
   out_6831228898308931743[151] = 0;
   out_6831228898308931743[152] = 1;
   out_6831228898308931743[153] = 0;
   out_6831228898308931743[154] = 0;
   out_6831228898308931743[155] = 0;
   out_6831228898308931743[156] = 0;
   out_6831228898308931743[157] = 0;
   out_6831228898308931743[158] = 0;
   out_6831228898308931743[159] = 0;
   out_6831228898308931743[160] = 0;
   out_6831228898308931743[161] = 0;
   out_6831228898308931743[162] = 0;
   out_6831228898308931743[163] = 0;
   out_6831228898308931743[164] = 0;
   out_6831228898308931743[165] = 0;
   out_6831228898308931743[166] = 0;
   out_6831228898308931743[167] = 0;
   out_6831228898308931743[168] = 0;
   out_6831228898308931743[169] = 0;
   out_6831228898308931743[170] = 0;
   out_6831228898308931743[171] = 1;
   out_6831228898308931743[172] = 0;
   out_6831228898308931743[173] = 0;
   out_6831228898308931743[174] = 0;
   out_6831228898308931743[175] = 0;
   out_6831228898308931743[176] = 0;
   out_6831228898308931743[177] = 0;
   out_6831228898308931743[178] = 0;
   out_6831228898308931743[179] = 0;
   out_6831228898308931743[180] = 0;
   out_6831228898308931743[181] = 0;
   out_6831228898308931743[182] = 0;
   out_6831228898308931743[183] = 0;
   out_6831228898308931743[184] = 0;
   out_6831228898308931743[185] = 0;
   out_6831228898308931743[186] = 0;
   out_6831228898308931743[187] = 0;
   out_6831228898308931743[188] = 0;
   out_6831228898308931743[189] = 0;
   out_6831228898308931743[190] = 1;
   out_6831228898308931743[191] = 0;
   out_6831228898308931743[192] = 0;
   out_6831228898308931743[193] = 0;
   out_6831228898308931743[194] = 0;
   out_6831228898308931743[195] = 0;
   out_6831228898308931743[196] = 0;
   out_6831228898308931743[197] = 0;
   out_6831228898308931743[198] = 0;
   out_6831228898308931743[199] = 0;
   out_6831228898308931743[200] = 0;
   out_6831228898308931743[201] = 0;
   out_6831228898308931743[202] = 0;
   out_6831228898308931743[203] = 0;
   out_6831228898308931743[204] = 0;
   out_6831228898308931743[205] = 0;
   out_6831228898308931743[206] = 0;
   out_6831228898308931743[207] = 0;
   out_6831228898308931743[208] = 0;
   out_6831228898308931743[209] = 1;
   out_6831228898308931743[210] = 0;
   out_6831228898308931743[211] = 0;
   out_6831228898308931743[212] = 0;
   out_6831228898308931743[213] = 0;
   out_6831228898308931743[214] = 0;
   out_6831228898308931743[215] = 0;
   out_6831228898308931743[216] = 0;
   out_6831228898308931743[217] = 0;
   out_6831228898308931743[218] = 0;
   out_6831228898308931743[219] = 0;
   out_6831228898308931743[220] = 0;
   out_6831228898308931743[221] = 0;
   out_6831228898308931743[222] = 0;
   out_6831228898308931743[223] = 0;
   out_6831228898308931743[224] = 0;
   out_6831228898308931743[225] = 0;
   out_6831228898308931743[226] = 0;
   out_6831228898308931743[227] = 0;
   out_6831228898308931743[228] = 1;
   out_6831228898308931743[229] = 0;
   out_6831228898308931743[230] = 0;
   out_6831228898308931743[231] = 0;
   out_6831228898308931743[232] = 0;
   out_6831228898308931743[233] = 0;
   out_6831228898308931743[234] = 0;
   out_6831228898308931743[235] = 0;
   out_6831228898308931743[236] = 0;
   out_6831228898308931743[237] = 0;
   out_6831228898308931743[238] = 0;
   out_6831228898308931743[239] = 0;
   out_6831228898308931743[240] = 0;
   out_6831228898308931743[241] = 0;
   out_6831228898308931743[242] = 0;
   out_6831228898308931743[243] = 0;
   out_6831228898308931743[244] = 0;
   out_6831228898308931743[245] = 0;
   out_6831228898308931743[246] = 0;
   out_6831228898308931743[247] = 1;
   out_6831228898308931743[248] = 0;
   out_6831228898308931743[249] = 0;
   out_6831228898308931743[250] = 0;
   out_6831228898308931743[251] = 0;
   out_6831228898308931743[252] = 0;
   out_6831228898308931743[253] = 0;
   out_6831228898308931743[254] = 0;
   out_6831228898308931743[255] = 0;
   out_6831228898308931743[256] = 0;
   out_6831228898308931743[257] = 0;
   out_6831228898308931743[258] = 0;
   out_6831228898308931743[259] = 0;
   out_6831228898308931743[260] = 0;
   out_6831228898308931743[261] = 0;
   out_6831228898308931743[262] = 0;
   out_6831228898308931743[263] = 0;
   out_6831228898308931743[264] = 0;
   out_6831228898308931743[265] = 0;
   out_6831228898308931743[266] = 1;
   out_6831228898308931743[267] = 0;
   out_6831228898308931743[268] = 0;
   out_6831228898308931743[269] = 0;
   out_6831228898308931743[270] = 0;
   out_6831228898308931743[271] = 0;
   out_6831228898308931743[272] = 0;
   out_6831228898308931743[273] = 0;
   out_6831228898308931743[274] = 0;
   out_6831228898308931743[275] = 0;
   out_6831228898308931743[276] = 0;
   out_6831228898308931743[277] = 0;
   out_6831228898308931743[278] = 0;
   out_6831228898308931743[279] = 0;
   out_6831228898308931743[280] = 0;
   out_6831228898308931743[281] = 0;
   out_6831228898308931743[282] = 0;
   out_6831228898308931743[283] = 0;
   out_6831228898308931743[284] = 0;
   out_6831228898308931743[285] = 1;
   out_6831228898308931743[286] = 0;
   out_6831228898308931743[287] = 0;
   out_6831228898308931743[288] = 0;
   out_6831228898308931743[289] = 0;
   out_6831228898308931743[290] = 0;
   out_6831228898308931743[291] = 0;
   out_6831228898308931743[292] = 0;
   out_6831228898308931743[293] = 0;
   out_6831228898308931743[294] = 0;
   out_6831228898308931743[295] = 0;
   out_6831228898308931743[296] = 0;
   out_6831228898308931743[297] = 0;
   out_6831228898308931743[298] = 0;
   out_6831228898308931743[299] = 0;
   out_6831228898308931743[300] = 0;
   out_6831228898308931743[301] = 0;
   out_6831228898308931743[302] = 0;
   out_6831228898308931743[303] = 0;
   out_6831228898308931743[304] = 1;
   out_6831228898308931743[305] = 0;
   out_6831228898308931743[306] = 0;
   out_6831228898308931743[307] = 0;
   out_6831228898308931743[308] = 0;
   out_6831228898308931743[309] = 0;
   out_6831228898308931743[310] = 0;
   out_6831228898308931743[311] = 0;
   out_6831228898308931743[312] = 0;
   out_6831228898308931743[313] = 0;
   out_6831228898308931743[314] = 0;
   out_6831228898308931743[315] = 0;
   out_6831228898308931743[316] = 0;
   out_6831228898308931743[317] = 0;
   out_6831228898308931743[318] = 0;
   out_6831228898308931743[319] = 0;
   out_6831228898308931743[320] = 0;
   out_6831228898308931743[321] = 0;
   out_6831228898308931743[322] = 0;
   out_6831228898308931743[323] = 1;
}
void h_4(double *state, double *unused, double *out_4862376992123294034) {
   out_4862376992123294034[0] = state[6] + state[9];
   out_4862376992123294034[1] = state[7] + state[10];
   out_4862376992123294034[2] = state[8] + state[11];
}
void H_4(double *state, double *unused, double *out_5444552897422292320) {
   out_5444552897422292320[0] = 0;
   out_5444552897422292320[1] = 0;
   out_5444552897422292320[2] = 0;
   out_5444552897422292320[3] = 0;
   out_5444552897422292320[4] = 0;
   out_5444552897422292320[5] = 0;
   out_5444552897422292320[6] = 1;
   out_5444552897422292320[7] = 0;
   out_5444552897422292320[8] = 0;
   out_5444552897422292320[9] = 1;
   out_5444552897422292320[10] = 0;
   out_5444552897422292320[11] = 0;
   out_5444552897422292320[12] = 0;
   out_5444552897422292320[13] = 0;
   out_5444552897422292320[14] = 0;
   out_5444552897422292320[15] = 0;
   out_5444552897422292320[16] = 0;
   out_5444552897422292320[17] = 0;
   out_5444552897422292320[18] = 0;
   out_5444552897422292320[19] = 0;
   out_5444552897422292320[20] = 0;
   out_5444552897422292320[21] = 0;
   out_5444552897422292320[22] = 0;
   out_5444552897422292320[23] = 0;
   out_5444552897422292320[24] = 0;
   out_5444552897422292320[25] = 1;
   out_5444552897422292320[26] = 0;
   out_5444552897422292320[27] = 0;
   out_5444552897422292320[28] = 1;
   out_5444552897422292320[29] = 0;
   out_5444552897422292320[30] = 0;
   out_5444552897422292320[31] = 0;
   out_5444552897422292320[32] = 0;
   out_5444552897422292320[33] = 0;
   out_5444552897422292320[34] = 0;
   out_5444552897422292320[35] = 0;
   out_5444552897422292320[36] = 0;
   out_5444552897422292320[37] = 0;
   out_5444552897422292320[38] = 0;
   out_5444552897422292320[39] = 0;
   out_5444552897422292320[40] = 0;
   out_5444552897422292320[41] = 0;
   out_5444552897422292320[42] = 0;
   out_5444552897422292320[43] = 0;
   out_5444552897422292320[44] = 1;
   out_5444552897422292320[45] = 0;
   out_5444552897422292320[46] = 0;
   out_5444552897422292320[47] = 1;
   out_5444552897422292320[48] = 0;
   out_5444552897422292320[49] = 0;
   out_5444552897422292320[50] = 0;
   out_5444552897422292320[51] = 0;
   out_5444552897422292320[52] = 0;
   out_5444552897422292320[53] = 0;
}
void h_10(double *state, double *unused, double *out_7778116796157672920) {
   out_7778116796157672920[0] = 9.8100000000000005*sin(state[1]) - state[4]*state[8] + state[5]*state[7] + state[12] + state[15];
   out_7778116796157672920[1] = -9.8100000000000005*sin(state[0])*cos(state[1]) + state[3]*state[8] - state[5]*state[6] + state[13] + state[16];
   out_7778116796157672920[2] = -9.8100000000000005*cos(state[0])*cos(state[1]) - state[3]*state[7] + state[4]*state[6] + state[14] + state[17];
}
void H_10(double *state, double *unused, double *out_620782389153173154) {
   out_620782389153173154[0] = 0;
   out_620782389153173154[1] = 9.8100000000000005*cos(state[1]);
   out_620782389153173154[2] = 0;
   out_620782389153173154[3] = 0;
   out_620782389153173154[4] = -state[8];
   out_620782389153173154[5] = state[7];
   out_620782389153173154[6] = 0;
   out_620782389153173154[7] = state[5];
   out_620782389153173154[8] = -state[4];
   out_620782389153173154[9] = 0;
   out_620782389153173154[10] = 0;
   out_620782389153173154[11] = 0;
   out_620782389153173154[12] = 1;
   out_620782389153173154[13] = 0;
   out_620782389153173154[14] = 0;
   out_620782389153173154[15] = 1;
   out_620782389153173154[16] = 0;
   out_620782389153173154[17] = 0;
   out_620782389153173154[18] = -9.8100000000000005*cos(state[0])*cos(state[1]);
   out_620782389153173154[19] = 9.8100000000000005*sin(state[0])*sin(state[1]);
   out_620782389153173154[20] = 0;
   out_620782389153173154[21] = state[8];
   out_620782389153173154[22] = 0;
   out_620782389153173154[23] = -state[6];
   out_620782389153173154[24] = -state[5];
   out_620782389153173154[25] = 0;
   out_620782389153173154[26] = state[3];
   out_620782389153173154[27] = 0;
   out_620782389153173154[28] = 0;
   out_620782389153173154[29] = 0;
   out_620782389153173154[30] = 0;
   out_620782389153173154[31] = 1;
   out_620782389153173154[32] = 0;
   out_620782389153173154[33] = 0;
   out_620782389153173154[34] = 1;
   out_620782389153173154[35] = 0;
   out_620782389153173154[36] = 9.8100000000000005*sin(state[0])*cos(state[1]);
   out_620782389153173154[37] = 9.8100000000000005*sin(state[1])*cos(state[0]);
   out_620782389153173154[38] = 0;
   out_620782389153173154[39] = -state[7];
   out_620782389153173154[40] = state[6];
   out_620782389153173154[41] = 0;
   out_620782389153173154[42] = state[4];
   out_620782389153173154[43] = -state[3];
   out_620782389153173154[44] = 0;
   out_620782389153173154[45] = 0;
   out_620782389153173154[46] = 0;
   out_620782389153173154[47] = 0;
   out_620782389153173154[48] = 0;
   out_620782389153173154[49] = 0;
   out_620782389153173154[50] = 1;
   out_620782389153173154[51] = 0;
   out_620782389153173154[52] = 0;
   out_620782389153173154[53] = 1;
}
void h_13(double *state, double *unused, double *out_315244521286775529) {
   out_315244521286775529[0] = state[3];
   out_315244521286775529[1] = state[4];
   out_315244521286775529[2] = state[5];
}
void H_13(double *state, double *unused, double *out_1610797434119768296) {
   out_1610797434119768296[0] = 0;
   out_1610797434119768296[1] = 0;
   out_1610797434119768296[2] = 0;
   out_1610797434119768296[3] = 1;
   out_1610797434119768296[4] = 0;
   out_1610797434119768296[5] = 0;
   out_1610797434119768296[6] = 0;
   out_1610797434119768296[7] = 0;
   out_1610797434119768296[8] = 0;
   out_1610797434119768296[9] = 0;
   out_1610797434119768296[10] = 0;
   out_1610797434119768296[11] = 0;
   out_1610797434119768296[12] = 0;
   out_1610797434119768296[13] = 0;
   out_1610797434119768296[14] = 0;
   out_1610797434119768296[15] = 0;
   out_1610797434119768296[16] = 0;
   out_1610797434119768296[17] = 0;
   out_1610797434119768296[18] = 0;
   out_1610797434119768296[19] = 0;
   out_1610797434119768296[20] = 0;
   out_1610797434119768296[21] = 0;
   out_1610797434119768296[22] = 1;
   out_1610797434119768296[23] = 0;
   out_1610797434119768296[24] = 0;
   out_1610797434119768296[25] = 0;
   out_1610797434119768296[26] = 0;
   out_1610797434119768296[27] = 0;
   out_1610797434119768296[28] = 0;
   out_1610797434119768296[29] = 0;
   out_1610797434119768296[30] = 0;
   out_1610797434119768296[31] = 0;
   out_1610797434119768296[32] = 0;
   out_1610797434119768296[33] = 0;
   out_1610797434119768296[34] = 0;
   out_1610797434119768296[35] = 0;
   out_1610797434119768296[36] = 0;
   out_1610797434119768296[37] = 0;
   out_1610797434119768296[38] = 0;
   out_1610797434119768296[39] = 0;
   out_1610797434119768296[40] = 0;
   out_1610797434119768296[41] = 1;
   out_1610797434119768296[42] = 0;
   out_1610797434119768296[43] = 0;
   out_1610797434119768296[44] = 0;
   out_1610797434119768296[45] = 0;
   out_1610797434119768296[46] = 0;
   out_1610797434119768296[47] = 0;
   out_1610797434119768296[48] = 0;
   out_1610797434119768296[49] = 0;
   out_1610797434119768296[50] = 0;
   out_1610797434119768296[51] = 0;
   out_1610797434119768296[52] = 0;
   out_1610797434119768296[53] = 0;
}
void h_14(double *state, double *unused, double *out_6821256641952652674) {
   out_6821256641952652674[0] = state[6];
   out_6821256641952652674[1] = state[7];
   out_6821256641952652674[2] = state[8];
}
void H_14(double *state, double *unused, double *out_2361764465126920024) {
   out_2361764465126920024[0] = 0;
   out_2361764465126920024[1] = 0;
   out_2361764465126920024[2] = 0;
   out_2361764465126920024[3] = 0;
   out_2361764465126920024[4] = 0;
   out_2361764465126920024[5] = 0;
   out_2361764465126920024[6] = 1;
   out_2361764465126920024[7] = 0;
   out_2361764465126920024[8] = 0;
   out_2361764465126920024[9] = 0;
   out_2361764465126920024[10] = 0;
   out_2361764465126920024[11] = 0;
   out_2361764465126920024[12] = 0;
   out_2361764465126920024[13] = 0;
   out_2361764465126920024[14] = 0;
   out_2361764465126920024[15] = 0;
   out_2361764465126920024[16] = 0;
   out_2361764465126920024[17] = 0;
   out_2361764465126920024[18] = 0;
   out_2361764465126920024[19] = 0;
   out_2361764465126920024[20] = 0;
   out_2361764465126920024[21] = 0;
   out_2361764465126920024[22] = 0;
   out_2361764465126920024[23] = 0;
   out_2361764465126920024[24] = 0;
   out_2361764465126920024[25] = 1;
   out_2361764465126920024[26] = 0;
   out_2361764465126920024[27] = 0;
   out_2361764465126920024[28] = 0;
   out_2361764465126920024[29] = 0;
   out_2361764465126920024[30] = 0;
   out_2361764465126920024[31] = 0;
   out_2361764465126920024[32] = 0;
   out_2361764465126920024[33] = 0;
   out_2361764465126920024[34] = 0;
   out_2361764465126920024[35] = 0;
   out_2361764465126920024[36] = 0;
   out_2361764465126920024[37] = 0;
   out_2361764465126920024[38] = 0;
   out_2361764465126920024[39] = 0;
   out_2361764465126920024[40] = 0;
   out_2361764465126920024[41] = 0;
   out_2361764465126920024[42] = 0;
   out_2361764465126920024[43] = 0;
   out_2361764465126920024[44] = 1;
   out_2361764465126920024[45] = 0;
   out_2361764465126920024[46] = 0;
   out_2361764465126920024[47] = 0;
   out_2361764465126920024[48] = 0;
   out_2361764465126920024[49] = 0;
   out_2361764465126920024[50] = 0;
   out_2361764465126920024[51] = 0;
   out_2361764465126920024[52] = 0;
   out_2361764465126920024[53] = 0;
}
#include <eigen3/Eigen/Dense>
#include <iostream>

typedef Eigen::Matrix<double, DIM, DIM, Eigen::RowMajor> DDM;
typedef Eigen::Matrix<double, EDIM, EDIM, Eigen::RowMajor> EEM;
typedef Eigen::Matrix<double, DIM, EDIM, Eigen::RowMajor> DEM;

void predict(double *in_x, double *in_P, double *in_Q, double dt) {
  typedef Eigen::Matrix<double, MEDIM, MEDIM, Eigen::RowMajor> RRM;

  double nx[DIM] = {0};
  double in_F[EDIM*EDIM] = {0};

  // functions from sympy
  f_fun(in_x, dt, nx);
  F_fun(in_x, dt, in_F);


  EEM F(in_F);
  EEM P(in_P);
  EEM Q(in_Q);

  RRM F_main = F.topLeftCorner(MEDIM, MEDIM);
  P.topLeftCorner(MEDIM, MEDIM) = (F_main * P.topLeftCorner(MEDIM, MEDIM)) * F_main.transpose();
  P.topRightCorner(MEDIM, EDIM - MEDIM) = F_main * P.topRightCorner(MEDIM, EDIM - MEDIM);
  P.bottomLeftCorner(EDIM - MEDIM, MEDIM) = P.bottomLeftCorner(EDIM - MEDIM, MEDIM) * F_main.transpose();

  P = P + dt*Q;

  // copy out state
  memcpy(in_x, nx, DIM * sizeof(double));
  memcpy(in_P, P.data(), EDIM * EDIM * sizeof(double));
}

// note: extra_args dim only correct when null space projecting
// otherwise 1
template <int ZDIM, int EADIM, bool MAHA_TEST>
void update(double *in_x, double *in_P, Hfun h_fun, Hfun H_fun, Hfun Hea_fun, double *in_z, double *in_R, double *in_ea, double MAHA_THRESHOLD) {
  typedef Eigen::Matrix<double, ZDIM, ZDIM, Eigen::RowMajor> ZZM;
  typedef Eigen::Matrix<double, ZDIM, DIM, Eigen::RowMajor> ZDM;
  typedef Eigen::Matrix<double, Eigen::Dynamic, EDIM, Eigen::RowMajor> XEM;
  //typedef Eigen::Matrix<double, EDIM, ZDIM, Eigen::RowMajor> EZM;
  typedef Eigen::Matrix<double, Eigen::Dynamic, 1> X1M;
  typedef Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> XXM;

  double in_hx[ZDIM] = {0};
  double in_H[ZDIM * DIM] = {0};
  double in_H_mod[EDIM * DIM] = {0};
  double delta_x[EDIM] = {0};
  double x_new[DIM] = {0};


  // state x, P
  Eigen::Matrix<double, ZDIM, 1> z(in_z);
  EEM P(in_P);
  ZZM pre_R(in_R);

  // functions from sympy
  h_fun(in_x, in_ea, in_hx);
  H_fun(in_x, in_ea, in_H);
  ZDM pre_H(in_H);

  // get y (y = z - hx)
  Eigen::Matrix<double, ZDIM, 1> pre_y(in_hx); pre_y = z - pre_y;
  X1M y; XXM H; XXM R;
  if (Hea_fun){
    typedef Eigen::Matrix<double, ZDIM, EADIM, Eigen::RowMajor> ZAM;
    double in_Hea[ZDIM * EADIM] = {0};
    Hea_fun(in_x, in_ea, in_Hea);
    ZAM Hea(in_Hea);
    XXM A = Hea.transpose().fullPivLu().kernel();


    y = A.transpose() * pre_y;
    H = A.transpose() * pre_H;
    R = A.transpose() * pre_R * A;
  } else {
    y = pre_y;
    H = pre_H;
    R = pre_R;
  }
  // get modified H
  H_mod_fun(in_x, in_H_mod);
  DEM H_mod(in_H_mod);
  XEM H_err = H * H_mod;

  // Do mahalobis distance test
  if (MAHA_TEST){
    XXM a = (H_err * P * H_err.transpose() + R).inverse();
    double maha_dist = y.transpose() * a * y;
    if (maha_dist > MAHA_THRESHOLD){
      R = 1.0e16 * R;
    }
  }

  // Outlier resilient weighting
  double weight = 1;//(1.5)/(1 + y.squaredNorm()/R.sum());

  // kalman gains and I_KH
  XXM S = ((H_err * P) * H_err.transpose()) + R/weight;
  XEM KT = S.fullPivLu().solve(H_err * P.transpose());
  //EZM K = KT.transpose(); TODO: WHY DOES THIS NOT COMPILE?
  //EZM K = S.fullPivLu().solve(H_err * P.transpose()).transpose();
  //std::cout << "Here is the matrix rot:\n" << K << std::endl;
  EEM I_KH = Eigen::Matrix<double, EDIM, EDIM>::Identity() - (KT.transpose() * H_err);

  // update state by injecting dx
  Eigen::Matrix<double, EDIM, 1> dx(delta_x);
  dx  = (KT.transpose() * y);
  memcpy(delta_x, dx.data(), EDIM * sizeof(double));
  err_fun(in_x, delta_x, x_new);
  Eigen::Matrix<double, DIM, 1> x(x_new);

  // update cov
  P = ((I_KH * P) * I_KH.transpose()) + ((KT.transpose() * R) * KT);

  // copy out state
  memcpy(in_x, x.data(), DIM * sizeof(double));
  memcpy(in_P, P.data(), EDIM * EDIM * sizeof(double));
  memcpy(in_z, y.data(), y.rows() * sizeof(double));
}




}
extern "C" {

void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_4, H_4, NULL, in_z, in_R, in_ea, MAHA_THRESH_4);
}
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_10, H_10, NULL, in_z, in_R, in_ea, MAHA_THRESH_10);
}
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_13, H_13, NULL, in_z, in_R, in_ea, MAHA_THRESH_13);
}
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_14, H_14, NULL, in_z, in_R, in_ea, MAHA_THRESH_14);
}
void pose_err_fun(double *nom_x, double *delta_x, double *out_8473717441464489562) {
  err_fun(nom_x, delta_x, out_8473717441464489562);
}
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_2292492001142962830) {
  inv_err_fun(nom_x, true_x, out_2292492001142962830);
}
void pose_H_mod_fun(double *state, double *out_4057829510229437954) {
  H_mod_fun(state, out_4057829510229437954);
}
void pose_f_fun(double *state, double dt, double *out_1487214538644814235) {
  f_fun(state,  dt, out_1487214538644814235);
}
void pose_F_fun(double *state, double dt, double *out_6831228898308931743) {
  F_fun(state,  dt, out_6831228898308931743);
}
void pose_h_4(double *state, double *unused, double *out_4862376992123294034) {
  h_4(state, unused, out_4862376992123294034);
}
void pose_H_4(double *state, double *unused, double *out_5444552897422292320) {
  H_4(state, unused, out_5444552897422292320);
}
void pose_h_10(double *state, double *unused, double *out_7778116796157672920) {
  h_10(state, unused, out_7778116796157672920);
}
void pose_H_10(double *state, double *unused, double *out_620782389153173154) {
  H_10(state, unused, out_620782389153173154);
}
void pose_h_13(double *state, double *unused, double *out_315244521286775529) {
  h_13(state, unused, out_315244521286775529);
}
void pose_H_13(double *state, double *unused, double *out_1610797434119768296) {
  H_13(state, unused, out_1610797434119768296);
}
void pose_h_14(double *state, double *unused, double *out_6821256641952652674) {
  h_14(state, unused, out_6821256641952652674);
}
void pose_H_14(double *state, double *unused, double *out_2361764465126920024) {
  H_14(state, unused, out_2361764465126920024);
}
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt) {
  predict(in_x, in_P, in_Q, dt);
}
}

const EKF pose = {
  .name = "pose",
  .kinds = { 4, 10, 13, 14 },
  .feature_kinds = {  },
  .f_fun = pose_f_fun,
  .F_fun = pose_F_fun,
  .err_fun = pose_err_fun,
  .inv_err_fun = pose_inv_err_fun,
  .H_mod_fun = pose_H_mod_fun,
  .predict = pose_predict,
  .hs = {
    { 4, pose_h_4 },
    { 10, pose_h_10 },
    { 13, pose_h_13 },
    { 14, pose_h_14 },
  },
  .Hs = {
    { 4, pose_H_4 },
    { 10, pose_H_10 },
    { 13, pose_H_13 },
    { 14, pose_H_14 },
  },
  .updates = {
    { 4, pose_update_4 },
    { 10, pose_update_10 },
    { 13, pose_update_13 },
    { 14, pose_update_14 },
  },
  .Hes = {
  },
  .sets = {
  },
  .extra_routines = {
  },
};

ekf_lib_init(pose)
