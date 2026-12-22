#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_err_fun(double *nom_x, double *delta_x, double *out_8473717441464489562);
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_2292492001142962830);
void pose_H_mod_fun(double *state, double *out_4057829510229437954);
void pose_f_fun(double *state, double dt, double *out_1487214538644814235);
void pose_F_fun(double *state, double dt, double *out_6831228898308931743);
void pose_h_4(double *state, double *unused, double *out_4862376992123294034);
void pose_H_4(double *state, double *unused, double *out_5444552897422292320);
void pose_h_10(double *state, double *unused, double *out_7778116796157672920);
void pose_H_10(double *state, double *unused, double *out_620782389153173154);
void pose_h_13(double *state, double *unused, double *out_315244521286775529);
void pose_H_13(double *state, double *unused, double *out_1610797434119768296);
void pose_h_14(double *state, double *unused, double *out_6821256641952652674);
void pose_H_14(double *state, double *unused, double *out_2361764465126920024);
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt);
}