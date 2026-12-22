#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void car_update_25(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_24(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_30(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_26(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_27(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_29(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_28(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_31(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_err_fun(double *nom_x, double *delta_x, double *out_3735752316123377674);
void car_inv_err_fun(double *nom_x, double *true_x, double *out_6610572980553012774);
void car_H_mod_fun(double *state, double *out_7060087255681914533);
void car_f_fun(double *state, double dt, double *out_5370332739600608887);
void car_F_fun(double *state, double dt, double *out_5975253262893261433);
void car_h_25(double *state, double *unused, double *out_5772749137002769620);
void car_H_25(double *state, double *unused, double *out_4889633858137607132);
void car_h_24(double *state, double *unused, double *out_4966619316657862732);
void car_H_24(double *state, double *unused, double *out_1311398821713554294);
void car_h_30(double *state, double *unused, double *out_3536277652022930814);
void car_H_30(double *state, double *unused, double *out_361937528009998934);
void car_h_26(double *state, double *unused, double *out_6846669563258093495);
void car_H_26(double *state, double *unused, double *out_1148130539263550908);
void car_h_27(double *state, double *unused, double *out_771075869341923975);
void car_H_27(double *state, double *unused, double *out_2585531599193942151);
void car_h_29(double *state, double *unused, double *out_2866373658912098375);
void car_H_29(double *state, double *unused, double *out_872168872324391118);
void car_h_28(double *state, double *unused, double *out_4187349158990993991);
void car_H_28(double *state, double *unused, double *out_4210230144745139456);
void car_h_31(double *state, double *unused, double *out_6047943199287275509);
void car_H_31(double *state, double *unused, double *out_521922437030199432);
void car_predict(double *in_x, double *in_P, double *in_Q, double dt);
void car_set_rotational_inertia(double x);
void car_set_center_to_front(double x);
void car_set_center_to_rear(double x);
void car_set_stiffness_front(double x);
void car_set_stiffness_rear(double x);
}