#include "i2c.h"
#include "bno.h"

#include "gpio.h"
#include "printf.h"
#include "sensors.h"
#include "hstimer.h"
#include "quaternionops.h"
#include "fk.h"
#include "control.h"
#include "so101.h"
#include "ik.h"
#include "timer.h"

#include "math.h"

#define PRINTS_ENABLED 0

#if PRINTS_ENABLED
#define DBG(call) do { call; } while (0)
#else
#define DBG(call) do { } while (0)
#endif


static const gpio_id_t led = GPIO_PD18;

static const quat_t INITIAL_POSITION = {0, 0, 20.0f,  13.0f};   // T4

static const float scale = 0.3f;

unsigned long last_robot_publish = 0;
unsigned long robot_publish_delay_ms = 20;


bool calibrated = false;
bool end_effector_calibrated = false;

quat_t end_effector_pos_offset = {0,0,0,0};

sensors_t* sensors;


static void check_restart(void){
    if(sensors->upper_bno->needs_restart){
        // DBG(printf("Restarting upper bno...\n"));
        sensor_stop_read();
        hstimer_disable(HSTIMER0);    
        sensors->upper_bno = setup_bno(sensors->upper_bno);
        hstimer_enable(HSTIMER0);
        sensor_begin_read();
    }

    if(sensors->lower_bno->needs_restart){
        // DBG(printf("Restarting lower bno...\n"));
        sensor_stop_read();
        hstimer_disable(HSTIMER0);    
        sensors->lower_bno = setup_bno(sensors->lower_bno);
        hstimer_enable(HSTIMER0);
        sensor_begin_read();
    }
}

static void ensure_calibrated(void){
    interrupts_global_disable();

    quat_t s = quat_from_rot(sensors->upper_bno->rotation);
    quat_t w = quat_from_rot(sensors->lower_bno->rotation);

    interrupts_global_enable();
    
    int pot = sensors->pot_ads->value;

    bool valid = (s.w != 0 || s.x != 0 || s.y != 0 || s.z != 0) 
    &&             (w.w != 0 || w.x != 0 || w.y != 0 || w.z != 0);

    if(!calibrated && valid){
        fk_calibrate(s, w, pot);
        calibrated = true;
    }


}

static void print_positions(quat_t elbow_pos, quat_t end_effector_pos){
    DBG(print_pos(elbow_pos, 0));
    DBG(print_pos(end_effector_pos, 1));
}


void init_control(void){
    gpio_init();
    gpio_set_output(led);
    gpio_write(led, 0);
    sensors = init_sensors();

    timer_delay(10);

    for(int i = 0; i < 4; i++){
        timer_delay_ms(250);
        gpio_write(led, 1);
        timer_delay_ms(250);
        gpio_write(led, 0);
    }


    

    so101_init();
    timer_delay_ms(1000);
    quat_t wrist_quat = {1, 0, 0, 0};

    joint_angles_t joint_angles_array[4] = {0};
    ik_calculate_joint_angles(INITIAL_POSITION, wrist_quat, 0, joint_angles_array);

    DBG(print_joint_angles(joint_angles_array[0], 0));
    DBG(print_joint_angles(joint_angles_array[1], 1));
    DBG(print_joint_angles(joint_angles_array[2], 2));
    DBG(print_joint_angles(joint_angles_array[3], 3));

    uint16_t out_servo_command[6];
    pick_ik_solution(joint_angles_array, out_servo_command);

    // clamp + LED indicator
    uint16_t before[6];
    for (int i = 0; i < 6; i++) before[i] = out_servo_command[i];

    DBG(printf("servo before clamp: %d %d %d %d %d %d\n",
       out_servo_command[0], out_servo_command[1], out_servo_command[2],
       out_servo_command[3], out_servo_command[4], out_servo_command[5]));

    clamp_pose(out_servo_command);

    DBG(printf("servo after clamp: %d %d %d %d %d %d\n",
       out_servo_command[0], out_servo_command[1], out_servo_command[2],
       out_servo_command[3], out_servo_command[4], out_servo_command[5]));



    bool clamped = false;
    for (int i = 0; i < 6; i++) {
        
        if (out_servo_command[i] != before[i]) { 
            clamped = true; 
            DBG(printf("Detected clamp!"));
            break;
        }
    }

    gpio_write(led, clamped);

    for (int step = 0; step < 200; step++) {
        uint16_t buf[6];
        move_safely(get_current_pos(), out_servo_command, buf);
        send_positions(buf, 6);
        uint16_t *cp = get_current_pos();
        for (int i = 0; i < 6; i++) cp[i] = buf[i];
        timer_delay_ms(20);
    }

    check_restart();

    timer_delay(1);

    for(int i = 0; i < 4; i++){
        timer_delay_ms(250);
        gpio_write(led, 1);
        timer_delay_ms(250);
        gpio_write(led, 0);
    }

    ensure_calibrated();

    gpio_write(led, 1);
    timer_delay(5);
    gpio_write(led, 0);
    

}

void control_loop(void){

    if (!calibrated) { ensure_calibrated(); return; }

    check_restart();


    if(!(timer_get_ticks()/TICKS_PER_USEC - last_robot_publish > robot_publish_delay_ms*1000)) return;

    last_robot_publish = timer_get_ticks()/TICKS_PER_USEC;

    interrupts_global_disable();

    quat_t real_quat_shoulder = quat_from_rot(sensors->upper_bno->rotation);
    quat_t real_quat_wrist    = quat_from_rot(sensors->lower_bno->rotation);

    interrupts_global_enable();


    quat_t quat_shoulder      = fk_generate_calibrated_shoulder(real_quat_shoulder);  
    quat_t quat_wrist         = fk_generate_calibrated_wrist(real_quat_wrist); 
    quat_t z_axis             = {0,0,0,1};

    float pot_rad             = fk_generate_calibrated_pot(sensors->pot_ads->value);

    quat_t quat_elbow         = quat_from_potentiometer(pot_rad, z_axis);

    quat_t end_effector_pos   =  fk_calculate_end_pose(quat_shoulder, quat_elbow, quat_wrist);

    quat_t end_effector_pos_scaled   ={0};
    end_effector_pos_scaled.w = end_effector_pos.w*scale;
    end_effector_pos_scaled.x = end_effector_pos.x*scale;
    end_effector_pos_scaled.y = end_effector_pos.y*scale;
    end_effector_pos_scaled.z = end_effector_pos.z*scale;

    quat_t elbow_pos          = fk_calculate_elbow_pos(quat_shoulder);
    quat_t wrist_orientation  = fk_calculate_wrist_orientation(quat_shoulder, quat_elbow, quat_wrist);

    if(!end_effector_calibrated && calibrated){
        end_effector_pos_offset = quat_add(quat_conjugate(end_effector_pos_scaled), INITIAL_POSITION);
        end_effector_calibrated = true;
    }



    print_positions(elbow_pos, end_effector_pos);

    joint_angles_t joint_angles_array[4] = {0};

    //TODO: INSERT GRIPPER RAD !!!!!

    float gripper_rad = touch_to_rad(sensors->hand_ads->value);
    bool retval = ik_calculate_joint_angles(quat_add(end_effector_pos_scaled, end_effector_pos_offset), wrist_orientation, gripper_rad, joint_angles_array);

    uint16_t out_servo_command[6];
    if (!pick_ik_solution(joint_angles_array, out_servo_command)) {
        return; 
    }

    // clamp + LED indicator
    uint16_t before[6];
    for (int i = 0; i < 6; i++) before[i] = out_servo_command[i];

    clamp_pose(out_servo_command);

    bool clamped = false;
    for (int i = 0; i < 6; i++) {
        if (out_servo_command[i] != before[i]) { clamped = true; break; }
    }
    gpio_write(led, clamped);

    
    uint16_t buf[6];
    move_safely(get_current_pos(), out_servo_command, buf);
    send_positions(buf, 6);
    uint16_t *cp = get_current_pos();
    for (int i = 0; i < 6; i++) cp[i] = buf[i];
    
    
    DBG(print_joint_angles(joint_angles_array[0], 0));
    DBG(print_joint_angles(joint_angles_array[1], 1));
    DBG(print_joint_angles(joint_angles_array[2], 2));
    DBG(print_joint_angles(joint_angles_array[3], 3));

    // print_ads_value(sensors->pot_ads);




}


void control_publish_sensors(){
    DBG(print_rot_vector(sensors->upper_bno));
    DBG(print_rot_vector(sensors->lower_bno));


    DBG(print_ads_value(sensors->pot_ads));
    DBG(print_ads_value(sensors->hand_ads));

}