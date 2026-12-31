#include "referee.h"
#include "string.h"
#include "stdio.h"
#include "CRC8_CRC16.h"
#include "protocol.h"

uint8_t RefereeSend[128] ={0};

frame_header_struct_t referee_receive_header;
frame_header_struct_t referee_send_header;

game_status_t game_status;
game_result_t game_result;
game_robot_HP_t game_robot_HP;

event_data_t event_data;
referee_warning_t referee_warning;
robot_status_t robot_status;
power_heat_data_t power_heat_data;
robot_pos_t robot_pos;
buff_t buff;
hurt_data_t hurt_data;
shoot_data_t shoot_data;
projectile_allowance_t projectile_allowance;
rfid_status_t rfid_status;

ground_robot_position_t ground_robot_position;
ext_client_custom_char_t robot_interaction_data;

/**
 * ?:?????????????????????????§µ???????????????????¦Ä???????????????????????????????????????????????????????????????????????????
 */

void Referee_Struct_Data_Init()
{
    memset(&referee_receive_header,0,sizeof(frame_header_struct_t));
    memset(&referee_send_header,0,sizeof(frame_header_struct_t));

    memset(&game_status,0,sizeof(game_status_t));
    memset(&game_result,0,sizeof(game_result_t));
    memset(&game_robot_HP,0,sizeof(game_robot_HP_t));

    memset(&event_data,0,sizeof(event_data_t));
    memset(&referee_warning,0,sizeof(referee_warning_t));
    memset(&robot_status,0,sizeof(robot_status_t));
    memset(&power_heat_data,0,sizeof(power_heat_data_t));
    memset(&robot_pos,0,sizeof(robot_pos_t));
    memset(&buff,0,sizeof(buff_t));
    memset(&hurt_data,0,sizeof(hurt_data_t));
    memset(&shoot_data,0,sizeof(shoot_data_t));
    memset(&projectile_allowance,0,sizeof(projectile_allowance_t));
    memset(&rfid_status,0,sizeof(rfid_status_t));

    memset(&ground_robot_position,0,sizeof(ground_robot_position_t));
    memset(&robot_interaction_data,0,sizeof(ext_client_custom_char_t));
}

void Referee_Data_Solve(uint8_t *frame)
{
    uint16_t cmd_id=0;
    uint8_t index=0;

    memcpy(&referee_receive_header,frame,sizeof(frame_header_struct_t));
    index+=sizeof(frame_header_struct_t);

    memcpy(&cmd_id,frame+index,sizeof(uint16_t));
    index+=sizeof(uint16_t);

    switch(cmd_id)
    {
        case GAME_STATUS_CMD_ID:
        {
            memcpy(&game_status,frame+index,sizeof(game_status_t));
        }
        break;

        case GAME_RESULT_CMD_ID:
        {
            memcpy(&game_result,frame+index,sizeof(game_result_t));
        }
        break;

        case GAME_ROBOT_HP_CMD_ID:
        {
            memcpy(&game_robot_HP,frame+index,sizeof(game_robot_HP_t));
        }
        break;

        case EVENT_DATA_CMD_ID:
        {
            memcpy(&event_data,frame+index,sizeof(event_data_t));
        }
        break;

        case REFEREE_WARNING_CMD_ID:
        {
            memcpy(&referee_warning,frame+index,sizeof(referee_warning_t));
        }
        break;

        case ROBOT_STATUS_CMD_ID:
        {
            memcpy(&robot_status,frame+index,sizeof(robot_status_t));
        }
        break;

        case POWER_HEAT_DATA_CMD_ID:
        {
            memcpy(&power_heat_data,frame+index,sizeof(power_heat_data_t));
        }
        break;

        case ROBOT_POS_CMD_ID:
        {
            memcpy(&robot_pos,frame+index,sizeof(robot_pos_t));
        }
        break;

        case BUFF_CMD_ID:
        {
            memcpy(&buff,frame+index,sizeof(buff_t));
        }
        break;

        case HURT_DATA_CMD_ID:
        {
            memcpy(&hurt_data,frame+index,sizeof(hurt_data_t));
        }
        break;

        case SHOOT_DATA_CMD_ID:
        {
            memcpy(&shoot_data,frame+index,sizeof(shoot_data_t));
        }
        break;

        case PROJECTILE_ALLOWANCE_CMD_ID:
        {
            memcpy(&projectile_allowance,frame+index,sizeof(projectile_allowance_t));
        }
        break;

        case RFID_STATUS_CMD_ID:
        {
            memcpy(&rfid_status,frame+index,sizeof(rfid_status_t));
        }
        break;

        case GROUND_ROBOT_POSITION:
        {
            memcpy(&ground_robot_position,frame+index,sizeof(ground_robot_position_t));
        }
        break;

        case ROBOT_INTERACTION_DATA_CMD_ID:
        {
            memcpy(&robot_interaction_data,frame+index,sizeof(ext_client_custom_char_t));
        }
        break;

        default:
        break;
    }
}

