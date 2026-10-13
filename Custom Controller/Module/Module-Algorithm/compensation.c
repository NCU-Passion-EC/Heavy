#include "compensation.h"
#include "arm_math.h"

Gravity_Comp_t Tor_Comp;	// 重力扭矩补偿

void Gravity_Compensation(Gravity_Comp_t *t, float p1_pos, float p2_pos, float p3_pos)
{
	// 传入的p1_pos，p2_pos和p3_pos都应向上转为正
	float G1 = PITCH1_LOADING * GRAVITY_ACC;
	float G2 = PITCH2_LOADING * GRAVITY_ACC;
	float G3 = PITCH3_LOADING * GRAVITY_ACC;
	float p1_angle = p1_pos + PITCH1_INIT_ANGLE;
	float p2_angle = p2_pos + PITCH1_2_INIT_ANGLE - p1_angle;
	float p3_angle = p3_pos + PI - PITCH2_3_INIT_ANGLE + p2_angle; 
	
	t->Pitch3 = G3 * PITCH3_Z3_DISTANCE * arm_cos_f32(p3_angle);
	t->Pitch2 = G2 * PITCH2_Z2_DISTANCE * arm_cos_f32(p2_angle) + G3 * (PITCH2_3_LENGTH * arm_cos_f32(p2_angle) + PITCH3_Z3_DISTANCE * arm_cos_f32(p3_angle));
//	t->Pitch1 = G1 * PITCH1_Z1_DISTANCE * arm_cos_f32(p1_angle) + G2 * (PITCH1_2_LENGTH * arm_cos_f32(p1_angle) - PITCH2_Z2_DISTANCE * arm_cos_f32(p2_angle)) \
//					+ G3 * (PITCH1_2_LENGTH * arm_cos_f32(p1_angle) - PITCH2_3_LENGTH * arm_cos_f32(p2_angle) - PITCH3_Z3_DISTANCE * arm_cos_f32(p3_angle));
}
