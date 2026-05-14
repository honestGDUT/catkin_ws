Header header

# ===== Desired position =====
float64 des_p_x
float64 des_p_y
float64 des_p_z

# ===== Desired velocity =====
float64 des_v_x
float64 des_v_y
float64 des_v_z

# ===== Actual (odom feedback) position =====
float64 fb_p_x
float64 fb_p_y
float64 fb_p_z

# ===== Actual (odom feedback) velocity =====
float64 fb_v_x
float64 fb_v_y
float64 fb_v_z

# ===== Feedback acceleration (from IMU) =====
float64 fb_a_x
float64 fb_a_y
float64 fb_a_z

# ===== Position error (des - odom) =====
float64 err_p_x
float64 err_p_y
float64 err_p_z

# ===== Velocity error (des - odom) =====
float64 err_v_x
float64 err_v_y
float64 err_v_z

# ===== Desired acceleration (controller output before thrust mapping) =====
float64 des_a_x
float64 des_a_y
float64 des_a_z

# ===== Desired attitude quaternion =====
float64 des_q_x
float64 des_q_y
float64 des_q_z
float64 des_q_w

# ===== Thrust =====
float64 des_thr
float64 hover_percentage
float64 thr_scale_compensate
float64 voltage
float64 thr2acc

# ===== Attitude error (axis-angle) =====
float64 err_axisang_x
float64 err_axisang_y
float64 err_axisang_z
float64 err_axisang_ang

# ===== Feedback body rates =====
float64 fb_rate_x
float64 fb_rate_y
float64 fb_rate_z

# ===== Current gains (for runtime monitoring) =====
float64 cur_Kp0
float64 cur_Kp1
float64 cur_Kp2
float64 cur_Kv0
float64 cur_Kv1
float64 cur_Kv2

# ===== Integral state (for anti-windup monitoring) =====
float64 int_e_p_x
float64 int_e_p_y
float64 int_e_p_z

