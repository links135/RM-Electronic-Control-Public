/***********************************************************************************
 * @文件referee.h
 * @说明:裁判系统文件
 * @版本:V1.0
 * @作者:曹锡
 * @日期:2025.1
 * ****************************************************************************** */
#ifndef __REFEREE_H
#define __REFEREE_H

/********************************** 文件包含 ************************************* */
#include "main.h"
#include "protocol.h"

/**
 * 警告:
 * 本文件根据"裁判系统串口协议附录"编写，相关命令码等需跟随官方设定，否则可能将面临裁判系统部分程序运行异常的结果
 * 赛季:ROBOMASTER 2025 
 */

/***********************************************************************************
 ******************************** 裁判系统串口协议 **********************************
 * ****************************************************************************** */

/**
 * bit(位、比特位):计算机的最小数据单位
 * byte(字节)
 * 1 byte = 8 bit
 * 一个字符=2字节
 * 1 KB = 1024 B
 * 字节就是Byte，也就是B
 * 位就是bit也是b
 * 1B=8b
 */

/***********************************************************************************
 ********************************** 串口协议格式 ************************************
 * ****************************************************************************** */

/**
 * 通信协议格式
 * 协议由四部分组成，分别是帧头、控制命令的ID、数据和帧尾组成
 * 一帧包含9+n个字节
 * 分别为:
 * frame_header     5-byte 
 * cmd_id           2-byte
 * data             n-byte
 * frame_tail       2-byte，CRC16，整包校验
 */

/**帧头详细定义
 * frame_header 格式 
 * 域               大小(字节)      偏移位置         详细描述
 * SOF              1-byte          0               数据帧起始字节，固定值为0xA5
 * data_length      2-byte          1               数据帧中data的长度
 * seq              1-byte          3               包序号
 * CRC8             1-byte          4               帧头CRC8校验 
 */

/**
 * 正常工作状态下，裁判系统数据延迟约为130ms，丢包率小于1%
 * 在赛场网络环境较恶劣时，裁判系统数据延迟约为200ms，丢包率约为3%
 */

/***********************************************************************************
 ***************************** 命令码ID和常规链路数据 *******************************
 * ****************************************************************************** */

/*说明                                  命令码              数据段长度*/
/*比赛状态数据，固定以1Hz频率发送       0x0001              11*/
typedef __packed struct 
{ 
  uint8_t game_type : 4;      //比赛类型
  uint8_t game_progress : 4;  //当前比赛阶段 
  uint16_t stage_remain_time; //当前阶段剩余时间，单位：秒
  uint64_t SyncTimeStamp;     //UNIX时间，当机器人正确连接到裁判系统的NTP服务器后生效
}game_status_t; 

/*比赛结果数据，比赛结束触发发送        0x0002    1*/
typedef __packed struct 
{ 
   uint8_t winner;            //对局结果
}game_result_t;

/*机器人血量数据，固定以3Hz频率发送     0x0003    32*/
typedef __packed struct 
{ 
 uint16_t red_1_robot_HP;    //红1英雄机器人血量。若该机器人未上场或者被罚下，则血量为0 
 uint16_t red_2_robot_HP;    //红2工程机器人血量 
 uint16_t red_3_robot_HP;    //红3步兵机器人血量
 uint16_t red_4_robot_HP;    //红4步兵机器人血量
 uint16_t red_7_robot_HP;    //红7哨兵机器人血量
 uint16_t red_outpost_HP;    //红方前哨站血量
 uint16_t red_base_HP;       //红方基地血量
 uint16_t blue_1_robot_HP;  //蓝1英雄机器人血量
 uint16_t blue_2_robot_HP;  //蓝2工程机器人血量
 uint16_t blue_3_robot_HP;  //蓝3步兵机器人血量
 uint16_t blue_4_robot_HP;  //蓝4步兵机器人血量
 uint16_t reserved;
 uint16_t blue_7_robot_HP;  //蓝7哨兵机器人血量
 uint16_t blue_outpost_HP;  //蓝方前哨站血量
 uint16_t blue_base_HP;     //蓝方基地血量
}game_robot_HP_t; 

/*场地事件数据，固定以1Hz频率发送   0x0101    4*/
typedef __packed struct 
{ 
  uint32_t event_data;        //场地占领状态
}event_data_t; 

/*裁判警告数据，己方判罚/判负时触发发送，其余时间以1Hz频率发送  0x0104     3*/
typedef __packed struct 
{ 
  uint8_t level;              //己方最后一次受到判罚的等级：
  uint8_t offending_robot_id; //己方最后一次受到判罚的违规机器人ID
  uint8_t count;              //己方最后一次受到判罚的违规机器人对应判罚等级的违规次数
}referee_warning_t; 

/**飞镖发射相关数据，固定以1Hz频率发送    0x0105  3  */
// typedef __packed struct 
// { 
//   uint8_t dart_remaining_time; //己方飞镖发射剩余时间，单位：秒 
//   uint16_t dart_info;          //被标击中目标、受击目标累计受击次数
// }dart_info_t;

/*机器人性能体系数据，固定以10Hz频率发送  0x0201  13 */
typedef __packed struct 
{ 
  uint8_t robot_id;                             //本机器人ID 
  uint8_t robot_level;                          //机器人等级
  uint16_t current_HP;                          //机器人当前血量
  uint16_t maximum_HP;                          //机器人血量上限
  uint16_t shooter_barrel_cooling_value;        //机器人射击热量每秒冷却值
  uint16_t shooter_barrel_heat_limit;           //机器人射击热量上限
  uint16_t chassis_power_limit;                 //机器人底盘功率上限
  uint8_t power_management_gimbal_output : 1;   //电源管理模块的输出情况：gimbal口输出
  uint8_t power_management_chassis_output : 1;  //电源管理模块的输出情况：  ：chassis口输出
  uint8_t power_management_shooter_output : 1;  //电源管理模块的输出情况：
}robot_status_t;

/*实时底盘缓冲能量和射击热量数据，固定以10Hz频率发送    0x0202  16*/
typedef __packed struct 
{ 
 uint16_t reserved_1;  		 		  
 uint16_t reserved_2; 				  
 float reserved_3; 					  
 uint16_t buffer_energy;              //缓冲能量（单位：J） 
 uint16_t shooter_17mm_1_barrel_heat; //第1个17mm发射机构的射击热量
 uint16_t shooter_17mm_2_barrel_heat; //第2个17mm发射机构的射击热量 
 uint16_t shooter_42mm_barrel_heat;   //42mm发射机构的射击热量
}power_heat_data_t; 

/*机器人位置数据，固定以1Hz频率发送 0x0203  16*/
typedef __packed struct 
{ 
  float x;      //本机器人位置x坐标，单位：m
  float y;      //本机器人位置y坐标，单位：m 
  float angle;  //本机器人测速模块的朝向，单位：度。正北为0度
}robot_pos_t;

/*机器人增益和底盘能量数据，固定以3Hz频率发送 0x0204  7*/
typedef __packed struct 
{ 
  uint8_t recovery_buff;  //机器人回血增益（百分比，值为10表示每秒恢复血量上限的10%）
  uint8_t cooling_buff;   //机器人射击热量冷却倍率（直接值，值为5表示5倍冷却）
  uint8_t defence_buff;   //机器人防御增益（百分比，值为50表示50%防御增益） 
  uint8_t vulnerability_buff; //机器人负防御增益（百分比，值为30表示-30%防御增益） 
  uint16_t attack_buff;       //机器人攻击增益（百分比，值为50表示50%攻击增益）
  uint8_t remaining_energy;   //bit 0-4：机器人剩余能量值反馈，以16进制标识机器人剩余能量值比例，仅在机器人剩余能量小于50%时反馈，其余默认反馈0x32。
}buff_t;

/*伤害状态数据，伤害发生后发送  0x0206  1*/
typedef __packed struct 
{ 
  uint8_t armor_id : 4;             //装甲板扣血原因类型
  uint8_t HP_deduction_reason : 4;  //：血量变化类型
}hurt_data_t; 

/*实时射击数据，弹丸发射后发送  0x0207  7*/
typedef __packed struct 
{ 
  uint8_t bullet_type;          //弹丸类型：
  uint8_t shooter_number;       //发射机构ID： 
  uint8_t launching_frequency;  //弹丸射速（单位：Hz） 
  float initial_speed;          //弹丸初速度（单位：m/s） 
}shoot_data_t;

/*允许发弹量，固定以10Hz频率发送  0x0208  6*/
typedef __packed struct 
{ 
  uint16_t projectile_allowance_17mm;   //17mm弹丸允许发弹量
  uint16_t projectile_allowance_42mm;   //42mm弹丸允许发弹量
  uint16_t remaining_gold_coin;         //剩余金币数量 
}projectile_allowance_t;

/*机器人RFID模块状态，固定以3Hz频率发送   0x0209  4*/
typedef __packed struct 
{ 
  uint32_t rfid_status; //是否已检测到该增益点RFID卡(检测基地、中央高地......)
}rfid_status_t;

/*飞镖选手端指令数据，固定以3Hz频率发送   0x020A  6*/
// typedef __packed struct 
// { 
//   uint8_t dart_launch_opening_status;     //当前飞镖发射站的状态： 
//   uint8_t reserved; 
//   uint16_t target_change_time;          //切换击打目标时的比赛剩余时间，单位：秒，无/未切换动作，默认为0。
//   uint16_t latest_launch_cmd_time;      //最后一次操作手确定发射指令时的比赛剩余时间，单位：秒，初始值为0。 
// }dart_client_cmd_t; 

/**场地围挡在红方补给站附近的交点为坐标原点，沿场地长边向蓝方为X轴正方向，沿场地短边向红方停机坪为Y轴正方向。 */
/*地面机器人位置数据，固定以1Hz频率发送 0x020B    40*/
typedef __packed struct 
{ 
 float hero_x;        //己方英雄机器人位置x轴坐标，单位：m 
 float hero_y;        //己方英雄机器人位置y轴坐标，单位：m 
 float engineer_x;    //己方工程机器人位置x轴坐标，单位：m 
 float engineer_y;    //己方工程机器人位置y轴坐标，单位：m 
 float standard_3_x;  //己方3号步兵机器人位置x轴坐标，单位：m
 float standard_3_y;  //己方3号步兵机器人位置y轴坐标，单位：m
 float standard_4_x;  //己方4号步兵机器人位置x轴坐标，单位：m
 float standard_4_y;  //己方4号步兵机器人位置y轴坐标，单位：m 
	
 float reserved_1;
 float reserved_2; 	
}ground_robot_position_t;

/**在对应机器人被标记进度≥100时发送1，被标记进度<100时发送0。 */
/*雷达标记进度数据，固定以1Hz频率发送   0x020C  1*/
// typedef __packed struct 
// { 
//   uint8_t mark_progress;  //对方1、2、3、4、哨兵的易伤情况
// }radar_mark_data_t; 

/*哨兵自主决策信息同步，固定以1Hz频率发送   0x020D  6*/
// typedef __packed struct 
// {  
//   uint32_t sentry_info;     //哨兵控制
//   uint16_t sentry_info_2;   //哨兵数据
// } sentry_info_t;

/*雷达自主决策信息同步，固定以1Hz频率发送   0x020E  1*/
// typedef __packed struct 
// { 
//   uint8_t radar_info;       //雷达是否拥有触发双倍易伤的机会
// } radar_info_t;



// typedef __packed struct //哨兵自主决策指令 0x0120
// { 
//  uint32_t sentry_cmd;  //详细的写哨兵的自己看
// } sentry_cmd_t;

// typedef __packed struct//雷达自主决策指令  0x0121
// { 
// uint8_t radar_cmd; //详细的写雷达的自己看
// } radar_cmd_t; 

/***********************************************************************************
 ********************************* 小地图交互数据 ***********************************
 * ****************************************************************************** */

/***********************************************************************************
 ********************************* 选手端下发数据 ***********************************
 * ****************************************************************************** */

/**
 * 云台手可通过选手端大地图向机器人发送固定数据  命令码为 0x0303，触发时发送，两次发送间隔不得低于0.5秒
 * 发送方式自己看
 */

/**
 * 半自动控制方式可通过选手端大地图向机器人发送固定数据
 * 命令码为0x0303，触发时发送，两次发送间隔不得低于3秒
 * 一台选择半自动控制方式的机器人既可以接收云台手发送的信息，也可以接收对应操作手的信息。
 * 两种信息的来源将在下表中“信息来源”中进行区别。 
 * 
 * 为降低机器人串口接收设备的偶发不稳定性对通信的影响， 0x0303 协议的发送机制有所特殊
 * 处理，具体如下：选手端触发 1 次发送后，服务器将以 100ms 的间隔向机器人额外发送 4
 * 次，共 5 次。此后，直到下一次选手端触发发送前，服务器都将以1Hz的频率持续定频发送
 * 最近一次的包。触发时的连续发送和 1Hz 定频发送计时相互独立。队伍需关注多次收到重复
 * 协议内容的处理方式。
 */

// typedef __packed struct //0x0303
// { 
// float target_position_x; // 0 4 目标位置x轴坐标，单位m  当发送目标机器人ID时，该值为0
// float target_position_y; //4  4 目标位置y轴坐标，单位m  当发送目标机器人ID时，该值为0
// uint8_t cmd_keyboard;   //8 1 云台手按下的键盘按钮通用键值  无按键按下，则为0
// uint8_t target_robot_id; //9  1 对方机器人ID  当发送坐标数据时，该值为0
// uint16_t cmd_source;    //10  2 信息来源ID  信息来源的ID，ID对应关系详见附录
// }map_command_t; 

/***********************************************************************************
 ********************************* 选手端接收数据 ***********************************
 * ****************************************************************************** */

/**选手端接收数据   雷达  通过常规链路向己方所有选手端发送对方机器人的坐标数据  该位置会在己方选手端小地图显示*/
// typedef __packed struct //0x0305
// {  
// uint16_t hero_position_x; //雷达的自己看
//   uint16_t hero_position_y; 
//   uint16_t engineer_position_x; 
//   uint16_t engineer_position_y; 
//   uint16_t infantry_3_position_x; 
//   uint16_t infantry_3_position_y; 
//   uint16_t infantry_4_position_x; 
//   uint16_t infantry_4_position_y; 
//   uint16_t infantry_5_position_x; 
//   uint16_t infantry_5_position_y; 
//   uint16_t sentry_position_x; 
//   uint16_t sentry_position_y; 
// } map_robot_data_t;

/**选手端接收数据   哨兵机器人/半自动控制机器人 通过常规链路向对应的操作手选手端发送路径坐标数据，该路径会在小地图上显示*/
// typedef __packed struct //0x0307
// { 
// uint8_t intention; 
// uint16_t start_position_x; 
// uint16_t start_position_y; 
// int8_t delta_x[49]; 
// int8_t delta_y[49]; 
// uint16_t sender_id; 
// }map_data_t;

/**选手端接收数据   己方机器人  通过常规链路向己方任意选手端发送自定义的消息，该消息会在己方选手端特定位置显示*/
typedef __packed struct //0x0308
{  
uint16_t sender_id;   //0 2 发送者的ID  需要校验发送者的ID正确性
uint16_t receiver_id; //2 2 接收者ID    需要校验接收者的ID正确性，仅支持发送己方选手端
uint8_t user_data[30]; //4  30  字符  以utf-16  格式编码发送，支持显示中文。编码发送时请注意数据的大小端问题
} custom_info_t; 

/***********************************************************************************
 ******************************** 图传链路数据说明 **********************************
 * ****************************************************************************** */

/***********************************************************************************
 ************************* 自定义控制器与机器人交互数据说明 **************************
 * ****************************************************************************** */

/**自定义控制器     操作手  图传链路    对应机器人*/
// typedef __packed struct //0x0302
// { 
// uint8_t data[x]; //0  30  自定义数据
// }custom_robot_data_t; 

/**自定义控制器     对应机器人  图传链路    操作手*/
// typedef __packed struct 
// { 
// uint8_t data[x];  //0 30  自定义数据
// }robot_custom_data_t; 

/***********************************************************************************
 ********************************** 键鼠遥控数据 ************************************
 * ****************************************************************************** */

/**通过遥控器发送的键鼠遥控数据将同步通过图传链路发送给对应机器人 */
typedef __packed struct 
{ 
int16_t mouse_x; //0 2 鼠标x轴移动速度，负值表示向左移动
int16_t mouse_y; //2 2 鼠标y轴移动速度，负值表示向下移动
int16_t mouse_z; //4 2 鼠标滚轮移动速度，负值标识向后滚动 
int8_t left_button_down; //6  1 鼠标左键是否按下:0为未按下;1为按下
int8_t right_button_down; //7 1 鼠标右键是否按下:0为未按下;1为按下
uint16_t keyboard_value; //8  2 键盘按键信息，每一个bit对应一个按钮，0为未按下;1为按下  
                          /**
                           * bit 0: W 键
                           * bit 1: S 键
                           * bit 2: A 键
                           * bit 3: D 键
                           * bit 4: Shift 键
                           * bit 5: Ctrl 键
                           * bit 6: Q 键
                           * bit 7: E 键
                           * bit 8: R 键
                           * bit 9: F 键
                           * bit 10: G 键
                           * bit 11: Z 键
                           * bit 12: X 键
                           * bit 13: C 键
                           * bit 14: V 键
                           * bit 15: B 键
                           */
uint16_t reserved; //保留位
}remote_control_t; 

/***********************************************************************************
 ********************************* 非链路数据说明 ***********************************
 * ****************************************************************************** */

/**操作手可使用自定义控制器模拟键鼠操作选手端 */
/**一次鼠标移动点击需要先发送鼠标未按下及指定位置的数据帧，再发送保持该位置时按下鼠标
的数据帧，最后发送保持该位置时鼠标未按下的数据帧 */
typedef __packed struct //0x0306
{ 
  uint16_t key_value; //搞自定义的自己看
  uint16_t x_position:12; 
  uint16_t mouse_left:4; 
  uint16_t y_position:12; 
  uint16_t mouse_right:4; 
  uint16_t reserved; 
}custom_client_data_t; 

typedef __packed struct //0x0101
{  
uint8_t figure_name[3];   //           0             3          图形名       在图形删除、修改等操作中，作为索引
uint32_t operate_tpye:3;  //            3             4         图形配置1     bit 0-2: 图形操作 0:空操作 1:增加 2:修改 3:删除 
uint32_t figure_tpye:3;   //bit 3-5:图形类型 0:直线 1:矩形 2: 正圆 3:椭圆 4:圆弧 5:浮点数 6:整型数 7:字符 
uint32_t layer:4;  //bit 6-9: 图层数(0-9) 
uint32_t color:4;  //bit 10-13:颜色  0:红/蓝(己方颜色) 1:黄色 2:绿色 3:橙色 4:紫红色 5:粉色 6:青色 7:黑色 8:白色
uint32_t details_a:9; //bit 14-31 根据绘制的图形不同，含义不同
uint32_t details_b:9; 
uint32_t width:10;  //              7             4         图形配置2 bit 0-9:线宽，建议字体大小与线宽比例为10:1
uint32_t start_x:11;  //bit 10-20:起点/圆心x坐标
uint32_t start_y:11;  //bit 21-31:起点/圆心y坐标
uint32_t details_c:10;  //          11            4         图形配置3         根据绘制的图形不同，含义不同
uint32_t details_d:11;  
uint32_t details_e:11;  
}interaction_figure_t;

typedef __packed struct //0x0110
{ 
  interaction_figure_t  grapic_data_struct; //0  2 数据的内容ID  0x0110
                                          //2 2 发送者ID  需要校验发送者的ID正确性
                                          //4 2 接收者ID  需要校验接收者的ID正确性，仅支持发送机器人对应的选手端
                                          //6 15  字符配置  详见图形数据配置
                                          
  uint8_t data[30];                         //21  30  字符  -
} ext_client_custom_character_t; 

/*机器人交互数据，发送方触发发送，频率上限为30Hz  0x0301    127*/
typedef __packed struct
{
  uint16_t data_cmd_id;   //数据段内容
  uint16_t sender_id;     //发送者ID
  uint16_t receiver_id;   //接收者ID
  ext_client_custom_character_t ext_client_custom_character;  //内容数据段、x最大为112
}ext_client_custom_char_t;


typedef __packed struct //0x0104
{ 
interaction_figure_t interaction_figure[7]; //0 15  图形1 与0x0101的数据段相同
                                            //15 15  图形2 与0x0101的数据段相同
                                            //30 15  图形3 与0x0101的数据段相同
                                            //45 15  图形4 与0x0101的数据段相同
                                            //60 15  图形5 与0x0101的数据段相同
                                            //75 15  图形6 与0x0101的数据段相同
                                            //90 15  图形7 与0x0101的数据段相同
}interaction_figure_4_t; 

typedef __packed struct  
{
  uint16_t data_cmd_id;   //数据段内容
  uint16_t sender_id;     //发送者ID
  uint16_t receiver_id;   //接收者ID
  interaction_figure_4_t interaction_figure_4;  //内容数据段、x最大为112
}ext_client_custom_graphic_t;

typedef __packed struct  
{
  uint16_t data_cmd_id;   //数据段内容
  uint16_t sender_id;     //发送者ID
  uint16_t receiver_id;   //接收者ID
}ext_client_custom_header_data_t;

void Referee_Struct_Data_Init(void);
void Referee_Data_Solve(uint8_t *frame);

#endif
