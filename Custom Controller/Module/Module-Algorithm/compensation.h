#ifndef __COMPENSATION_H
#define __COMPENSATION_H

#define GRAVITY_ACC		9.8f	// N/kg
#define PITCH1_LOADING	0.440f	// pitch1的负载(不包括pitch1电机)，算上pitch2电机质量，不包括pitch2和pitch3负载，kg
#define PITCH2_LOADING	0.285f	// pitch2的负载(不包括pitch2电机)，算上pitch3电机质量，不包括pitch3负载，kg
#define PITCH3_LOADING	0.000f	// pitch3的负载(不包括pitch3电机)，kg

#define PITCH1_2_LENGTH	0.142f	// 杆1的长度，m
#define PITCH2_3_LENGTH	0.000f	// 杆2的长度，m
#define PITCH1_Z1_DISTANCE	0.135f	// pitch1轴到负载质心的距离，m
#define PITCH2_Z2_DISTANCE	0.129f	// pitch2轴到负载质心的距离，m
#define PITCH3_Z3_DISTANCE	0.000f	// pitch3轴到负载质心的距离，m

#define PITCH1_INIT_ANGLE	0.033f	// pitch1杆自然放置时与水平面的夹角，rad
#define PITCH1_2_INIT_ANGLE	0.505f	// pitch1杆和pitch2杆自然放置时的夹角，rad
#define PITCH2_3_INIT_ANGLE	0.000f	// pitch2杆和pitch3杆自然放置时的夹角，rad



typedef struct
{
	float Pitch1;
	float Pitch2;
	float Pitch3;
} Gravity_Comp_t;

extern Gravity_Comp_t Tor_Comp;
void Gravity_Compensation(Gravity_Comp_t *t, float p1_pos, float p2_pos, float p3_pos);

#endif
