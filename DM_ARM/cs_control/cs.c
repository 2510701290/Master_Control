// 重力补偿
float G_ton1(float angle1, float ml1)
{
	float N;
	N = cos(angle1) * ml1;
	return N;
}

float G_ton2(float angle1, float ml1)
{
	float N;
	N = sin(angle1) * ml1;
	return N;
}

float P_R_P_angle(float Angle_PR, float Angle_R, float Angle_RP)
{
	return atan2f(sinf(Angle_PR) * sinf(Angle_R), cosf(Angle_PR)) + Angle_RP;
}

float P_P_G_Save(float angle, float moment, float base_moment)
{
	return cosf(angle) * moment + (base_moment);
}

// float P_R_P_GP_Save(float Angle_PR, float Angle_R, float Angle_RP, float moment, float base_moment)
// {
// 	float angle = atan2f(sinf(Angle_RP) * sinf(Angle_R), cosf(Angle_RP));
// 	return (cosf(angle + Angle_PR) * sinf(Angle_R) * moment) + base_moment;
// }

float P_R_P_GP_Save(float Angle_PR,float Angle_R,float Angle_RP,float moment,float base_moment)
{
	float angle = atan2f(sinf(Angle_PR) * cosf(Angle_R), cosf(Angle_PR)) + Angle_RP;
	return cosf(angle) * cosf(Angle_R) * moment + base_moment;
}


float P_R_P_GR_Save(float Angle_PR, float Angle_R, float Angle_RP, float moment, float base_moment)
{
	//	float angle = atan2f(sinf(Angle_RP) * sinf(Angle_R), cosf(Angle_RP)) ;
	// return cosf(Angle_R) * sinf(Angle_RP) * sinf(Angle_PR) * moment + base_moment;
	//	return cosf(Angle_R) * cosf(Angle_PR) * moment + base_moment;
	return sinf(Angle_R) * cosf(Angle_PR) * sinf(Angle_RP) * moment + base_moment;
}
float fk_reset_angle[7] = {0.0000f, 1.5651f,-0.4566f, 0.0000f, 0.0449175835f,  0.0000f, 0.0000f};

float bi_g_save[8] = {0,0,0,0,0,0,0,0};
float bi_g_k1_1 = -15,
	  bi_g_k1_2 = 1.5f,
	  bi_g_b1 = -0.5f,
	  bi_g_k2_1 = 4.6f,
	  bi_g_k2_2 = -0.8f,
	  bi_g_b2 = -0.2f,
	  bi_g_k3 = -0.05f,
	  bi_g_b3 = 0.00f,
	  bi_g_k4 = -0.45f,
	  bi_g_b4 = 0.0f;

void cs(void)
{
    if (DM_4340_1.DM_update() == HAL_OK)
    {
        DM_4340_1.update_PI_mang_inf_basic_zeromang();
        fk_motor_angle[0] = (DM_4340_1.mang_inf - fk_reset_angle[0]);

        controler.update(0);

        MO_flag[0]++;
    }
    else if (DM_6248_2.DM_update() == HAL_OK)
    {
        DM_6248_2.update_PI_mang_inf_basic_zeromang();
        fk_motor_angle[1] = -(DM_6248_2.mang_inf - fk_reset_angle[1]);
        
        bi_g_save[1] = P_P_G_Save(fk_motor_angle[1],
                                    bi_g_k1_1,
                                    -(bi_g_save[2] * bi_g_k1_2) + bi_g_b1);
        
        controler.update(1);

        MO_flag[1]++;
    }
    else if (DM_4340_3.DM_update() == HAL_OK)
    {
        DM_4340_3.update_PI_mang_inf_basic_zeromang();

        fk_motor_angle[2] = (DM_4340_3.mang_inf - fk_reset_angle[2]) / 1.5f;
        
        bi_g_save[2] = P_P_G_Save(fk_motor_angle[1] + fk_motor_angle[2] - 1.5708f,
                                    bi_g_k2_1,
                                    -(cosf( fk_motor_angle[1] + fk_motor_angle[2] - 1.5708f + bi_motor_angle[4]) * bi_g_k2_2) + bi_g_b2);
        controler.update(2);
        
        MO_flag[2]++;
    }
    else if (DM_4310_4.DM_update() == HAL_OK)
    {
        DM_4310_4.update_PI_mang_inf_basic_zeromang();
        fk_motor_angle[3] = (DM_4310_4.mang_inf - fk_reset_angle[3]);

        bi_g_save[3] = P_R_P_GR_Save(fk_motor_angle[1] + fk_motor_angle[2] - 1.5708f,
                                        fk_motor_angle[3] + 3.14159293f,
                                    fk_motor_angle[4],
                                    bi_g_k3,
                                    bi_g_b3);

        controler.update(3);

        MO_flag[3]++;
    }
    else if (DM_4310_5.DM_update() == HAL_OK)
    {
        DM_4310_5.update_PI_mang_inf_basic_zeromang();
        fk_motor_angle[4] = (DM_4310_5.mang_inf - fk_reset_angle[4]);
        
            bi_g_save[4] = P_R_P_GP_Save(fk_motor_angle[1] + fk_motor_angle[2] - 1.5708f,
                                        fk_motor_angle[3] + 3.141593f,
                                        fk_motor_angle[4],
                                        bi_g_k4,
                                        bi_g_b4);

        controler.update(4);

        MO_flag[4]++;
    }
    // else if (DM_4310_6.DM_update() == HAL_OK)
    // {
    //     DM_4310_6.update_PI_mang_inf_basic_zeromang();
    //     fk_motor_angle[5] =   DM_4310_6.mang_inf - Catch_angle - c_cl;
        
    //     controler.update(5);
    //     if(gripper_wheel_mode == 1)
    //     {
    //         MD_Tar_Mang = dm4310_gripper_target;
    //         MO_flag[5]++;
    //     }
    //     else
    //     {
    //         MD_Tar_Mang = controler.ctrl.target_angle[5] + Tar_Catch_angle + c_cl;//原DM_4030_6的目标
    //     }
        
    // }
}