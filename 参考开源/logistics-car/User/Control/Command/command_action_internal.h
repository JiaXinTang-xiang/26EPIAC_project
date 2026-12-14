#ifndef COMMAND_ACTION_INTERNAL_H
#define COMMAND_ACTION_INTERNAL_H

/* 鏈烘瀹炵幇绉佹湁澶达細涓氬姟灞傚彧浣跨敤 Command_Pro.h銆?
 * 鍞竴涓婁笅鏂囩敱缁熶竴鍏ュ彛鎸佹湁锛屽瓙妯″潡鏄惧紡浼犲叆锛涘彲璋冨弬鏁颁粛鍦?User/Config銆?*/
#include "Command_Pro.h"
#include "action_config.h"
#include <math.h>

/*============================== 鏈烘鎵ц鏋氫妇锛氫繚鐣欏師鏁板€间笌鎺掑垪 ==============================*/
typedef enum
{
  COMMAND_PRO_TRANSFER_NONE = 0U,                                             // 鏈櫥璁版惉杩愭ā寮?
  COMMAND_PRO_TRANSFER_MODE_RT,                                               // 杞洏婧愭Ы浣嶅埌鍦嗙幆鏅€氭斁缃?
  COMMAND_PRO_TRANSFER_MODE_RT_M,                                             // 杞洏婧愭Ы浣嶅埌鍦嗙幆鍫嗗彔鏀剧疆
  COMMAND_PRO_TRANSFER_MODE_RG                                                // 鍦嗙幆婧愪綅鍒拌浆鐩樻Ы浣嶅洖鏀?
}Command_Pro_Transfer_Mode_t;

typedef enum
{
  COMMAND_PRO_GP_MODE_NORMAL = 0,                                             // 杞洏鍙栫墿鍚庢寜鏅€氭祦绋嬪浣?
  COMMAND_PRO_GP_MODE_G,                                                      // 杞洏鍙栫墿鍚庤拷鍔?g 楂樺害閲婃斁
  COMMAND_PRO_GP_MODE_M,                                                      // 杞洏鍙栫墿鍚庤拷鍔?m 楂樺害閲婃斁
  COMMAND_PRO_GP_MODE_RING_G,                                                 // 杞洏鍙栫墿鍚庤繘鍏ュ渾鐜?g 楂樺害閲婃斁
  COMMAND_PRO_GP_MODE_RING_M                                                  // 杞洏鍙栫墿鍚庤繘鍏ュ渾鐜?m 楂樺害閲婃斁
}Command_Pro_Gp_Mode_t;

typedef enum
{
  COMMAND_PRO_STATE_IDLE = 0,                                                 // 绌洪棽锛涙竻闄ゆ帴缁樁娈?

  /*============================== Claw,g鍛戒护 ==============================*/
  CLAW_G_STATE_OPEN,                                                          // 寮犲紑澶圭埅
  CLAW_G_STATE_WAIT_OPEN,                                                     // 绛夊緟寮犵埅绋冲畾
  CLAW_G_STATE_LIFT_DOWN,                                                     // 涓嬪彂涓嬮檷鐩爣
  CLAW_G_STATE_WAIT_LIFT_DOWN,                                                // 绛夊緟涓嬮檷杩愬姩棰勭畻涓庨樁娈电瓑寰?
  CLAW_G_STATE_CLOSE,                                                         // 闂悎澶圭埅
  CLAW_G_STATE_WAIT_CLOSE,                                                    // 绛夊緟闂埅绋冲畾
  CLAW_G_STATE_LIFT_UP,                                                       // 涓嬪彂鎶崌鐩爣
  CLAW_G_STATE_WAIT_LIFT_UP,                                                  // 绛夊緟鎶崌杩愬姩棰勭畻涓庨樁娈电瓑寰?

  /*============================== Claw,p鍛戒护 ==============================*/
  CLAW_P_STATE_OPEN,                                                          // 寮犲紑澶圭埅
  CLAW_P_STATE_WAIT_OPEN,                                                     // 绛夊緟寮犵埅绋冲畾
  CLAW_P_STATE_LIFT_DOWN,                                                     // 涓嬪彂涓嬮檷鐩爣
  CLAW_P_STATE_WAIT_LIFT_DOWN,                                                // 绛夊緟涓嬮檷杩愬姩棰勭畻涓庨樁娈电瓑寰?
  CLAW_P_STATE_CLOSE,                                                         // 闂悎澶圭埅
  CLAW_P_STATE_WAIT_CLOSE,                                                    // 绛夊緟闂埅绋冲畾
  CLAW_P_STATE_LIFT_UP,                                                       // 涓嬪彂鎶崌鐩爣
  CLAW_P_STATE_WAIT_LIFT_UP,                                                  // 绛夊緟鎶崌杩愬姩棰勭畻涓庨樁娈电瓑寰?

  /*============================== pp,1鍛戒护 ==============================*/
  PP_1_STATE_LIFT_HOME,                                                       // 鍑嗗鍔ㄤ綔寮€濮嬫椂鐨勫崌闄嶅Э鎬?
  PP_1_STATE_WAIT_LIFT_HOME,                                                  // 绛夊緟鍒濆鍗囬檷濮挎€佺ǔ瀹?
  PP_1_STATE_SET_TARGET,                                                      // 璁剧疆鏀剧疆杈惧銆佷几缂╁拰杞洏濮挎€?
  PP_1_STATE_WAIT_DM,                                                         // 鎺ㄨ繘骞剁瓑寰呰揪濡欒蒋浠舵枩鍧?
  PP_1_STATE_WAIT_DM_DELAY,                                                   // 绛夊緟杈惧杞欢鏂滃潯鍚庣殑绋冲畾鏃堕棿
  PP_1_STATE_LIFT_PREOPEN,                                                    // 涓嬮檷鍒伴噴鏀鹃珮搴?
  PP_1_STATE_WAIT_LIFT_PREOPEN,                                               // 绛夊緟閲婃斁楂樺害鐨勮繍鍔ㄩ绠椾笌绋冲畾鏃堕棿
  PP_1_STATE_OPEN,                                                            // 寮犲紑澶圭埅
  PP_1_STATE_WAIT_OPEN,                                                       // 绛夊緟寮犵埅绋冲畾
  PP_1_STATE_LIFT_RETURN,                                                     // 涓嬪彂瀹夊叏杩斿洖楂樺害
  PP_1_STATE_WAIT_LIFT_RETURN,                                                // 绛夊緟杩斿洖楂樺害杩愬姩棰勭畻涓庣ǔ瀹氭椂闂?
  PP_1_STATE_RESET,                                                           // 鎸夊師椤哄簭澶嶄綅鏈烘瀯
  PP_1_STATE_WAIT_RESET,                                                      // 绛夊緟澶嶄綅鎴栨墽琛屾湯浠惰椹朵氦鎺?

  /*============================== pp,2鍛戒护 ==============================*/
  PP_2_STATE_LIFT_HOME,                                                       // 鍑嗗鍔ㄤ綔寮€濮嬫椂鐨勫崌闄嶅Э鎬?
  PP_2_STATE_WAIT_LIFT_HOME,                                                  // 绛夊緟鍒濆鍗囬檷濮挎€佺ǔ瀹?
  PP_2_STATE_SET_TARGET,                                                      // 璁剧疆鏀剧疆杈惧銆佷几缂╁拰杞洏濮挎€?
  PP_2_STATE_WAIT_DM,                                                         // 鎺ㄨ繘骞剁瓑寰呰揪濡欒蒋浠舵枩鍧?
  PP_2_STATE_WAIT_DM_DELAY,                                                   // 绛夊緟杈惧杞欢鏂滃潯鍚庣殑绋冲畾鏃堕棿
  PP_2_STATE_LIFT_PREOPEN,                                                    // 涓嬮檷鍒伴噴鏀鹃珮搴?
  PP_2_STATE_WAIT_LIFT_PREOPEN,                                               // 绛夊緟閲婃斁楂樺害鐨勮繍鍔ㄩ绠椾笌绋冲畾鏃堕棿
  PP_2_STATE_OPEN,                                                            // 寮犲紑澶圭埅
  PP_2_STATE_WAIT_OPEN,                                                       // 绛夊緟寮犵埅绋冲畾
  PP_2_STATE_LIFT_RETURN,                                                     // 涓嬪彂瀹夊叏杩斿洖楂樺害
  PP_2_STATE_WAIT_LIFT_RETURN,                                                // 绛夊緟杩斿洖楂樺害杩愬姩棰勭畻涓庣ǔ瀹氭椂闂?
  PP_2_STATE_RESET,                                                           // 鎸夊師椤哄簭澶嶄綅鏈烘瀯
  PP_2_STATE_WAIT_RESET,                                                      // 绛夊緟澶嶄綅鎴栨墽琛屾湯浠惰椹朵氦鎺?

  /*============================== pp,3鍛戒护 ==============================*/
  PP_3_STATE_LIFT_HOME,                                                       // 鍑嗗鍔ㄤ綔寮€濮嬫椂鐨勫崌闄嶅Э鎬?
  PP_3_STATE_WAIT_LIFT_HOME,                                                  // 绛夊緟鍒濆鍗囬檷濮挎€佺ǔ瀹?
  PP_3_STATE_SET_TARGET,                                                      // 璁剧疆鏀剧疆杈惧銆佷几缂╁拰杞洏濮挎€?
  PP_3_STATE_WAIT_DM,                                                         // 鎺ㄨ繘骞剁瓑寰呰揪濡欒蒋浠舵枩鍧?
  PP_3_STATE_WAIT_DM_DELAY,                                                   // 绛夊緟杈惧杞欢鏂滃潯鍚庣殑绋冲畾鏃堕棿
  PP_3_STATE_LIFT_PREOPEN,                                                    // 涓嬮檷鍒伴噴鏀鹃珮搴?
  PP_3_STATE_WAIT_LIFT_PREOPEN,                                               // 绛夊緟閲婃斁楂樺害鐨勮繍鍔ㄩ绠椾笌绋冲畾鏃堕棿
  PP_3_STATE_OPEN,                                                            // 寮犲紑澶圭埅
  PP_3_STATE_WAIT_OPEN,                                                       // 绛夊緟寮犵埅绋冲畾
  PP_3_STATE_LIFT_RETURN,                                                     // 涓嬪彂瀹夊叏杩斿洖楂樺害
  PP_3_STATE_WAIT_LIFT_RETURN,                                                // 绛夊緟杩斿洖楂樺害杩愬姩棰勭畻涓庣ǔ瀹氭椂闂?
  PP_3_STATE_RESET,                                                           // 鎸夊師椤哄簭澶嶄綅鏈烘瀯
  PP_3_STATE_WAIT_RESET,                                                      // 绛夊緟澶嶄綅鎴栨墽琛屾湯浠惰椹朵氦鎺?

  /*============================== gp,1鍛戒护 ==============================*/
  GP_1_STATE_LIFT_HOME,                                                       // 鍑嗗鍔ㄤ綔寮€濮嬫椂鐨勫崌闄嶅Э鎬?
  GP_1_STATE_WAIT_LIFT_HOME,                                                  // 绛夊緟鍒濆鍗囬檷濮挎€佺ǔ瀹?
  GP_1_STATE_OPEN,                                                            // 寮犲紑澶圭埅
  GP_1_STATE_WAIT_DM,                                                         // 鎺ㄨ繘骞剁瓑寰呰揪濡欒蒋浠舵枩鍧?
  GP_1_STATE_WAIT_DM_DELAY,                                                   // 绛夊緟杈惧杞欢鏂滃潯鍚庣殑绋冲畾鏃堕棿
  GP_1_STATE_LIFT_DOWN,                                                       // 涓嬪彂涓嬮檷鐩爣
  GP_1_STATE_WAIT_LIFT_DOWN,                                                  // 绛夊緟涓嬮檷杩愬姩棰勭畻涓庨樁娈电瓑寰?
  GP_1_STATE_CLOSE,                                                           // 闂悎澶圭埅
  GP_1_STATE_WAIT_CLOSE,                                                      // 绛夊緟闂埅绋冲畾
  GP_1_STATE_LIFT_UP,                                                         // 涓嬪彂鎶崌鐩爣
  GP_1_STATE_WAIT_LIFT_UP,                                                    // 绛夊緟鎶崌杩愬姩棰勭畻涓庨樁娈电瓑寰?
  GP_1_STATE_EXTRA_EXTEND,                                                    // 浼稿嚭鍒拌拷鍔犻噴鏀惧Э鎬?
  GP_1_STATE_WAIT_EXTRA_EXTEND,                                               // 绛夊緟杩藉姞浼稿嚭濮挎€佺ǔ瀹?
  GP_1_STATE_EXTRA_LIFT_DOWN,                                                 // 涓嬮檷鍒?g/m 杩藉姞閲婃斁楂樺害
  GP_1_STATE_WAIT_EXTRA_LIFT_DOWN,                                            // 绛夊緟杩藉姞涓嬮檷杩愬姩棰勭畻涓庣ǔ瀹氭椂闂?
  GP_1_STATE_EXTRA_OPEN,                                                      // 杩藉姞閲婃斁寮犵埅
  GP_1_STATE_WAIT_EXTRA_OPEN,                                                 // 绛夊緟杩藉姞閲婃斁寮犵埅绋冲畾
  GP_1_STATE_EXTRA_LIFT_RETURN,                                               // 杩藉姞閲婃斁鍚庢姮鍗?
  GP_1_STATE_WAIT_EXTRA_LIFT_RETURN,                                          // 绛夊緟杩藉姞鎶崌杩愬姩棰勭畻涓庣ǔ瀹氭椂闂?
  GP_1_STATE_RESET,                                                           // 鎸夊師椤哄簭澶嶄綅鏈烘瀯
  GP_1_STATE_WAIT_RESET,                                                      // 绛夊緟澶嶄綅鎴栨墽琛屾湯浠惰椹朵氦鎺?

  /*============================== gp,2鍛戒护 ==============================*/
  GP_2_STATE_LIFT_HOME,                                                       // 鍑嗗鍔ㄤ綔寮€濮嬫椂鐨勫崌闄嶅Э鎬?
  GP_2_STATE_WAIT_LIFT_HOME,                                                  // 绛夊緟鍒濆鍗囬檷濮挎€佺ǔ瀹?
  GP_2_STATE_OPEN,                                                            // 寮犲紑澶圭埅
  GP_2_STATE_WAIT_DM,                                                         // 鎺ㄨ繘骞剁瓑寰呰揪濡欒蒋浠舵枩鍧?
  GP_2_STATE_WAIT_DM_DELAY,                                                   // 绛夊緟杈惧杞欢鏂滃潯鍚庣殑绋冲畾鏃堕棿
  GP_2_STATE_LIFT_DOWN,                                                       // 涓嬪彂涓嬮檷鐩爣
  GP_2_STATE_WAIT_LIFT_DOWN,                                                  // 绛夊緟涓嬮檷杩愬姩棰勭畻涓庨樁娈电瓑寰?
  GP_2_STATE_CLOSE,                                                           // 闂悎澶圭埅
  GP_2_STATE_WAIT_CLOSE,                                                      // 绛夊緟闂埅绋冲畾
  GP_2_STATE_LIFT_UP,                                                         // 涓嬪彂鎶崌鐩爣
  GP_2_STATE_WAIT_LIFT_UP,                                                    // 绛夊緟鎶崌杩愬姩棰勭畻涓庨樁娈电瓑寰?
  GP_2_STATE_EXTRA_EXTEND,                                                    // 浼稿嚭鍒拌拷鍔犻噴鏀惧Э鎬?
  GP_2_STATE_WAIT_EXTRA_EXTEND,                                               // 绛夊緟杩藉姞浼稿嚭濮挎€佺ǔ瀹?
  GP_2_STATE_EXTRA_LIFT_DOWN,                                                 // 涓嬮檷鍒?g/m 杩藉姞閲婃斁楂樺害
  GP_2_STATE_WAIT_EXTRA_LIFT_DOWN,                                            // 绛夊緟杩藉姞涓嬮檷杩愬姩棰勭畻涓庣ǔ瀹氭椂闂?
  GP_2_STATE_EXTRA_OPEN,                                                      // 杩藉姞閲婃斁寮犵埅
  GP_2_STATE_WAIT_EXTRA_OPEN,                                                 // 绛夊緟杩藉姞閲婃斁寮犵埅绋冲畾
  GP_2_STATE_EXTRA_LIFT_RETURN,                                               // 杩藉姞閲婃斁鍚庢姮鍗?
  GP_2_STATE_WAIT_EXTRA_LIFT_RETURN,                                          // 绛夊緟杩藉姞鎶崌杩愬姩棰勭畻涓庣ǔ瀹氭椂闂?
  GP_2_STATE_RESET,                                                           // 鎸夊師椤哄簭澶嶄綅鏈烘瀯
  GP_2_STATE_WAIT_RESET,                                                      // 绛夊緟澶嶄綅鎴栨墽琛屾湯浠惰椹朵氦鎺?

  /*============================== gp,3鍛戒护 ==============================*/
  GP_3_STATE_LIFT_HOME,                                                       // 鍑嗗鍔ㄤ綔寮€濮嬫椂鐨勫崌闄嶅Э鎬?
  GP_3_STATE_WAIT_LIFT_HOME,                                                  // 绛夊緟鍒濆鍗囬檷濮挎€佺ǔ瀹?
  GP_3_STATE_OPEN,                                                            // 寮犲紑澶圭埅
  GP_3_STATE_WAIT_DM,                                                         // 鎺ㄨ繘骞剁瓑寰呰揪濡欒蒋浠舵枩鍧?
  GP_3_STATE_WAIT_DM_DELAY,                                                   // 绛夊緟杈惧杞欢鏂滃潯鍚庣殑绋冲畾鏃堕棿
  GP_3_STATE_LIFT_DOWN,                                                       // 涓嬪彂涓嬮檷鐩爣
  GP_3_STATE_WAIT_LIFT_DOWN,                                                  // 绛夊緟涓嬮檷杩愬姩棰勭畻涓庨樁娈电瓑寰?
  GP_3_STATE_CLOSE,                                                           // 闂悎澶圭埅
  GP_3_STATE_WAIT_CLOSE,                                                      // 绛夊緟闂埅绋冲畾
  GP_3_STATE_LIFT_UP,                                                         // 涓嬪彂鎶崌鐩爣
  GP_3_STATE_WAIT_LIFT_UP,                                                    // 绛夊緟鎶崌杩愬姩棰勭畻涓庨樁娈电瓑寰?
  GP_3_STATE_EXTRA_EXTEND,                                                    // 浼稿嚭鍒拌拷鍔犻噴鏀惧Э鎬?
  GP_3_STATE_WAIT_EXTRA_EXTEND,                                               // 绛夊緟杩藉姞浼稿嚭濮挎€佺ǔ瀹?
  GP_3_STATE_EXTRA_LIFT_DOWN,                                                 // 涓嬮檷鍒?g/m 杩藉姞閲婃斁楂樺害
  GP_3_STATE_WAIT_EXTRA_LIFT_DOWN,                                            // 绛夊緟杩藉姞涓嬮檷杩愬姩棰勭畻涓庣ǔ瀹氭椂闂?
  GP_3_STATE_EXTRA_OPEN,                                                      // 杩藉姞閲婃斁寮犵埅
  GP_3_STATE_WAIT_EXTRA_OPEN,                                                 // 绛夊緟杩藉姞閲婃斁寮犵埅绋冲畾
  GP_3_STATE_EXTRA_LIFT_RETURN,                                               // 杩藉姞閲婃斁鍚庢姮鍗?
  GP_3_STATE_WAIT_EXTRA_LIFT_RETURN,                                          // 绛夊緟杩藉姞鎶崌杩愬姩棰勭畻涓庣ǔ瀹氭椂闂?
  GP_3_STATE_RESET,                                                           // 鎸夊師椤哄簭澶嶄綅鏈烘瀯
  GP_3_STATE_WAIT_RESET,                                                      // 绛夊緟澶嶄綅鎴栨墽琛屾湯浠惰椹朵氦鎺?

  /*============================== gr,1/2/3鍛戒护 ==============================*/
  GR_PICK_STATE_OPEN,                                                         // 寮犲紑澶圭埅
  GR_PICK_STATE_WAIT_OPEN,                                                    // 绛夊緟寮犵埅绋冲畾
  GR_PICK_STATE_SET_POSITION,                                                 // 璁剧疆鍦嗙幆杈惧鍜屼几缂╁Э鎬?
  GR_PICK_STATE_WAIT_DM,                                                      // 鎺ㄨ繘骞剁瓑寰呰揪濡欒蒋浠舵枩鍧?
  GR_PICK_STATE_LIFT_DOWN,                                                    // 涓嬪彂涓嬮檷鐩爣
  GR_PICK_STATE_WAIT_LIFT_DOWN,                                               // 绛夊緟涓嬮檷杩愬姩棰勭畻涓庨樁娈电瓑寰?
  GR_PICK_STATE_CLOSE,                                                        // 闂悎澶圭埅
  GR_PICK_STATE_WAIT_CLOSE,                                                   // 绛夊緟闂埅绋冲畾
  GR_PICK_STATE_LIFT_UP,                                                      // 涓嬪彂鎶崌鐩爣
  GR_PICK_STATE_WAIT_LIFT_UP,                                                 // 绛夊緟鎶崌杩愬姩棰勭畻涓庨樁娈电瓑寰?

  TRANSFER_STATE_SOURCE_HOME,                                                 // 鍑嗗鎼繍婧愪綅鍗囬檷濮挎€?
  TRANSFER_STATE_WAIT_SOURCE_HOME,                                            // 绛夊緟婧愪綅鍒濆鍗囬檷濮挎€?
  TRANSFER_STATE_SOURCE_SET,                                                  // 鍐荤粨鏃у悗鍙扮洰鏍囧苟璁剧疆婧愪綅濮挎€?
  TRANSFER_STATE_SOURCE_WAIT_DM,                                              // 绛夊緟婧愪綅杈惧杞欢鏂滃潯
  TRANSFER_STATE_SOURCE_LIFT_DOWN,                                            // 婧愪綅寮犵埅骞朵笅闄嶅彇鐗?
  TRANSFER_STATE_SOURCE_WAIT_LIFT_DOWN,                                       // 绛夊緟婧愪綅涓嬮檷杩愬姩棰勭畻
  TRANSFER_STATE_SOURCE_CLOSE,                                                // 婧愪綅闂埅鎶撳彇
  TRANSFER_STATE_SOURCE_WAIT_CLOSE,                                           // 绛夊緟婧愪綅闂埅绋冲畾
  TRANSFER_STATE_SOURCE_LIFT_SAFE,                                            // 鍙栫墿鍚庢姮鍗囧埌瀹夊叏楂樺害
  TRANSFER_STATE_WAIT_SOURCE_LIFT_SAFE,                                       // 绛夊緟鍙栫墿鍚庡畨鍏ㄦ姮鍗?
  TRANSFER_STATE_TARGET_SET,                                                  // 璁剧疆鎼繍鐩爣浣嶅Э鎬?
  TRANSFER_STATE_TARGET_WAIT_DM,                                              // 绛夊緟鐩爣浣嶈揪濡欒蒋浠舵枩鍧?
  TRANSFER_STATE_TARGET_LIFT_DOWN,                                            // 涓嬮檷鍒版櫘閫氭垨鍫嗗彔閲婃斁楂樺害
  TRANSFER_STATE_TARGET_WAIT_LIFT_DOWN,                                       // 绛夊緟鐩爣浣嶄笅闄嶈繍鍔ㄩ绠?
  TRANSFER_STATE_TARGET_OPEN,                                                 // 鐩爣浣嶅紶鐖噴鏀?
  TRANSFER_STATE_TARGET_WAIT_OPEN,                                            // 绛夊緟鐩爣浣嶉噴鏀剧ǔ瀹?
  TRANSFER_STATE_TARGET_LIFT_RETURN,                                          // 鐩爣浣嶆姮鍗囧苟鍦ㄦ湯浠舵ā寮忓彂甯冮噴鏀句簨浠?
  TRANSFER_STATE_WAIT_TARGET_LIFT_RETURN,                                     // 绛夊緟鐩爣浣嶈繑鍥為珮搴﹁繍鍔ㄩ绠?
  TRANSFER_STATE_RESET_EXTEND,                                                // 鍥炵缉鍒板師澶嶄綅鐩爣
  TRANSFER_STATE_WAIT_RESET_EXTEND,                                           // 绛夊緟鍥炵缉骞跺鐞嗛鍙栨垨鏈欢琛岄┒浜ゆ帴
  TRANSFER_STATE_RESET_DM,                                                    // 涓嬪彂鍘熻揪濡欏浣嶈蒋浠舵枩鍧?
  TRANSFER_STATE_WAIT_RESET_DM,                                               // 鎸佺画鎺ㄨ繘骞剁瓑寰呭浣嶈蒋浠舵枩鍧?

  /*============================== Ring1/2/3,g/m鍛戒护 ==============================*/
  RING_STATE_LIFT_SAFE,                                                       // 鎶崌鍒板渾鐜綔涓氬畨鍏ㄩ珮搴?
  RING_STATE_WAIT_LIFT_SAFE,                                                  // 绛夊緟鍦嗙幆瀹夊叏楂樺害杩愬姩棰勭畻
  RING_STATE_SET_POSITION,                                                    // 璁剧疆鍦嗙幆杈惧鍜屼几缂╁Э鎬?
  RING_STATE_WAIT_DM,                                                         // 鎺ㄨ繘骞剁瓑寰呰揪濡欒蒋浠舵枩鍧?
  RING_STATE_WAIT_DM_DELAY,                                                   // 绛夊緟杈惧杞欢鏂滃潯鍚庣殑绋冲畾鏃堕棿
  RING_STATE_LIFT_DOWN,                                                       // 涓嬪彂涓嬮檷鐩爣
  RING_STATE_WAIT_LIFT_DOWN,                                                  // 绛夊緟涓嬮檷杩愬姩棰勭畻涓庨樁娈电瓑寰?
  RING_STATE_OPEN,                                                            // 寮犲紑澶圭埅
  RING_STATE_WAIT_OPEN,                                                       // 绛夊緟寮犵埅绋冲畾
  RING_STATE_LIFT_RETURN,                                                     // 涓嬪彂瀹夊叏杩斿洖楂樺害
  RING_STATE_WAIT_LIFT_RETURN,                                                // 绛夊緟杩斿洖楂樺害杩愬姩棰勭畻涓庣ǔ瀹氭椂闂?
  RING_STATE_RESET_EXTEND,                                                    // 鍥炵缉鍒板師澶嶄綅鐩爣
  RING_STATE_WAIT_RESET_EXTEND,                                               // 绛夊緟鍥炵缉骞跺鐞嗛鍙栨垨鏈欢琛岄┒浜ゆ帴
  RING_STATE_RESET_DM,                                                        // 涓嬪彂鍘熻揪濡欏浣嶈蒋浠舵枩鍧?
  RING_STATE_WAIT_RESET_DM,                                                   // 鎸佺画鎺ㄨ繘骞剁瓑寰呭浣嶈蒋浠舵枩鍧?

  /*============================== p1鍛戒护 ==============================*/
  P1_STATE_CLAW_P,                                                            // 鎺ョ画 Claw,p 鍩虹澶瑰彇
  P1_STATE_PP_1,                                                              // 鎺ョ画 pp,1 鏀剧疆
  P1_STATE_FINISH,                                                            // 鍙戝竷缁勫悎鍔ㄤ綔瀹屾垚骞惰繘鍏ョ┖闂?

  /*============================== p2鍛戒护 ==============================*/
  P2_STATE_CLAW_P,                                                            // 鎺ョ画 Claw,p 鍩虹澶瑰彇
  P2_STATE_PP_2,                                                              // 鎺ョ画 pp,2 鏀剧疆
  P2_STATE_FINISH,                                                            // 鍙戝竷缁勫悎鍔ㄤ綔瀹屾垚骞惰繘鍏ョ┖闂?

  /*============================== p3鍛戒护 ==============================*/
  P3_STATE_CLAW_P,                                                            // 鎺ョ画 Claw,p 鍩虹澶瑰彇
  P3_STATE_PP_3,                                                              // 鎺ョ画 pp,3 鏀剧疆
  P3_STATE_FINISH,                                                            // 鍙戝竷缁勫悎鍔ㄤ綔瀹屾垚骞惰繘鍏ョ┖闂?

  /*============================== g1鍛戒护 ==============================*/
  G1_STATE_CLAW_G,                                                            // 鎺ョ画 Claw,g 鍩虹澶瑰彇
  G1_STATE_PP_1,                                                              // 鎺ョ画 pp,1 鏀剧疆
  G1_STATE_FINISH,                                                            // 鍙戝竷缁勫悎鍔ㄤ綔瀹屾垚骞惰繘鍏ョ┖闂?

  /*============================== g2鍛戒护 ==============================*/
  G2_STATE_CLAW_G,                                                            // 鎺ョ画 Claw,g 鍩虹澶瑰彇
  G2_STATE_PP_2,                                                              // 鎺ョ画 pp,2 鏀剧疆
  G2_STATE_FINISH,                                                            // 鍙戝竷缁勫悎鍔ㄤ綔瀹屾垚骞惰繘鍏ョ┖闂?

  /*============================== g3鍛戒护 ==============================*/
  G3_STATE_CLAW_G,                                                            // 鎺ョ画 Claw,g 鍩虹澶瑰彇
  G3_STATE_PP_3,                                                              // 鎺ョ画 pp,3 鏀剧疆
  G3_STATE_FINISH,                                                            // 鍙戝竷缁勫悎鍔ㄤ綔瀹屾垚骞惰繘鍏ョ┖闂?

  /*============================== End鍛戒护 ==============================*/
  END_DM_TO_0,                                                                // 璁剧疆 End 杈惧褰掍綅鐩爣
  END_UP_TO_0,                                                                // 绛夊緟鍚庤缃?End 鍗囬檷褰掍綅鐩爣
  END_PU_TO_0,                                                                // 绛夊緟鍚庤缃?End 浼哥缉褰掍綅鐩爣
  END_OPEN                                                                    // 绛夊緟鍚庡紶鐖苟缁撴潫 End

}Command_Pro_State_t;

/*============================== 鏈烘杩愯涓婁笅鏂囷細鐘舵€佸瓧娈典笉鏄彲璋冨弬鏁?==============================*/
typedef struct
{
  Command_Pro_State_t state;                                     // 褰撳墠鏈烘鍔ㄤ綔闃舵锛涙灇涓惧€兼部鐢ㄥ師鏂囦欢
  Command_Pro_State_t follow_state;                              // 瀛愬姩浣滃畬鎴愬悗鐨勬帴缁樁娈碉紱鍐冲畾鍘熸枡涓撶敤绛夊緟
  Command_Pro_Result_t result;                                   // 鏈€杩戝姩浣滅粨鏋滐紱淇濈暀鍘熸湁鍚勫懡浠ゅ彂甯冪粨鏋滅殑宸紓
  Command_Pro_Gp_Mode_t gp_mode;                                 // 杞洏鍙栫墿鍚庣画閲婃斁妯″紡锛氭櫘閫氥€乬/m 鎴栧渾鐜?g/m
  uint32_t deadline_tick;                                        // 褰撳墠闃舵绛夊緟鎴鏃跺埢锛屽崟浣?ms锛涜繍鍔ㄩ绠楄繕闇€鍚屾椂婊¤冻
  uint8_t ring_index;                                            // 鍦嗙幆缂栧彿锛屾椿鍔ㄩ樁娈靛彇 1..3锛涚┖闂插垵濮嬪寲涓?0
  float ring_dm_target;                                          // 鍦嗙幆/鎼繍褰撳墠杈惧杞欢鏂滃潯鐩爣锛屽崟浣?rad
  uint8_t gr_index;                                              // 鐙珛鍦嗙幆鍙栫墿缂栧彿锛屾椿鍔ㄩ樁娈靛彇 1..3
  bool gr_release;                                               // 鍦嗙幆鍙栨斁鐨勫す鐖噴鏀炬柟寮忔爣璁?
  Command_Pro_Transfer_Mode_t transfer_mode;                     // RT銆丷T_M銆丷G 鎼繍妯″紡锛孨ONE 琛ㄧず鏈櫥璁?
  uint8_t transfer_source_index;                                 // 鎼繍婧愭Ы浣?鍦嗙幆缂栧彿锛?..3
  uint8_t transfer_target_index;                                 // 鎼繍鐩爣妲戒綅/鍦嗙幆缂栧彿锛?..3
  uint32_t transfer_source_lift_safe_position;                   // 褰撳墠 RT/RT_M 鍙栫墿鍚庣殑婧愪綅鍗囬檷瀹夊叏浣嶇疆锛屽崟浣 pulse
  uint32_t pending_source_lift_safe_position;                    // 涓嬩竴涓柊 RT/RT_M 鍔ㄤ綔寮€濮嬫椂寰呭簲鐢ㄧ殑婧愪綅瀹夊叏浣嶇疆
  bool direct_work_handoff;                                      // 末件安全收尾后是否直接交接行驶姿态
  bool final_pick_complete;                                     // 末件源夹爪闭合等待已完成；仅授权原料区并行离场
  bool final_release_complete;                                   // 鏈欢寮犵埅绛夊緟宸茬粨鏉燂紱璇ヤ簨浠舵湰韬笉鎺堟潈搴曠洏绂诲紑
  bool final_travel_target_pending;                             // 末件离场达妙目标已下发但尚未确认到位
  uint32_t transfer_handoff_timeout_tick;                       // 末件 RG 复位/姿态交接总超时，单位 ms；防止 pending 标志异常时永久占用执行器
  float travel_dm_target;                                        // 鏈欢琛岄┒浜ゆ帴杈惧鐩爣锛屽崟浣?rad锛涗氦鎺ュ悗鐢卞悗鍙版帹杩?
  bool next_source_valid;                                        // 鏄惁宸茬櫥璁颁笅涓€婧愪綅棰勫彇锛涗笌鏈欢琛岄┒浜ゆ帴浜掓枼
  bool next_source_turntable;                                    // 涓嬩竴棰勫彇婧愭槸鍚︿负杞洏锛沠alse 琛ㄧず鍦嗙幆
  uint8_t next_source_index;                                     // 涓嬩竴棰勫彇婧愮紪鍙凤紝1..3锛涙棤棰勫彇鏃朵负 0
  uint32_t next_source_lift_safe_position;                       // 涓嬩竴婧愬彇鐗╁墠鐨勫崌闄嶅畨鍏ㄤ綅缃€佺敤浜庣洰鏍囨斁鏂欏悗鍥炲崌
  bool next_source_lift_safe_position_valid;                     // 是否已为下一来源登记独立升降安全高度
  bool prefetched_source_valid;                                 // 已为下一次搬运启动达妙/伸缩预取，下一次 SOURCE_SET 必须复用
  bool prefetched_source_turntable;                              // 已预取来源是否为自身转盘
  uint8_t prefetched_source_index;                               // 已预取来源槽位/圆环编号，1..3
  uint32_t prefetched_source_extend_position;                    // 已预取来源对应的伸缩目标，避免重复视觉计算并保证达妙/伸缩使用同一组目标
  float pp_1_dm_target;                                          // 绗?1 妲芥斁缃揪濡欒蒋浠舵枩鍧＄洰鏍囷紝鍗曚綅 rad
  float pp_2_dm_target;                                          // 绗?2 妲芥斁缃揪濡欒蒋浠舵枩鍧＄洰鏍囷紝鍗曚綅 rad
  float pp_3_dm_target;                                          // 绗?3 妲芥斁缃揪濡欒蒋浠舵枩鍧＄洰鏍囷紝鍗曚綅 rad
  float gp_1_dm_target;                                          // 绗?1 妲藉彇鐗╄揪濡欒蒋浠舵枩鍧＄洰鏍囷紝鍗曚綅 rad
  float gp_2_dm_target;                                          // 绗?2 妲藉彇鐗╄揪濡欒蒋浠舵枩鍧＄洰鏍囷紝鍗曚綅 rad
  float gp_3_dm_target;                                          // 绗?3 妲藉彇鐗╄揪濡欒蒋浠舵枩鍧＄洰鏍囷紝鍗曚綅 rad
} CommandActionContext_t;

/*============================== 鍐呴儴鍔ㄤ綔鎺ュ彛锛歝tx 蹇呴』鎸囧悜鏈夋晥涓婁笅鏂?==============================*/
static inline bool CommandAction_IsBusy(const CommandActionContext_t *ctx)
{
  return ctx->state != COMMAND_PRO_STATE_IDLE;
}


/*============================== 鍏辩敤绛夊緟涓庡け璐ワ細鍐呴儴鎺ュ彛 ==============================*/
bool Command_Pro_Is_Raw_Pick(CommandActionContext_t *ctx);
uint32_t Command_Pro_Raw_Wait(CommandActionContext_t *ctx, uint32_t normal_wait, uint32_t raw_wait);
bool Command_Pro_Time_Reached(uint32_t now, uint32_t deadline);
void Command_Pro_Mark_Failed(CommandActionContext_t *ctx);
/*============================== 鍩虹澶瑰彇锛氬唴閮ㄦ帴鍙?==============================*/
bool CommandAction_Claw_g(CommandActionContext_t *ctx);
bool CommandAction_Claw_p(CommandActionContext_t *ctx);
bool CommandActionClaw_Process(CommandActionContext_t *ctx, uint32_t now);
/*============================== 杞洏鏀剧疆锛氬唴閮ㄦ帴鍙?==============================*/
bool CommandAction_Pp_1(CommandActionContext_t *ctx);
bool CommandAction_Pp_2(CommandActionContext_t *ctx);
bool CommandAction_Pp_3(CommandActionContext_t *ctx);
bool CommandActionPlace_Process(CommandActionContext_t *ctx, uint32_t now);
/*============================== 杞洏鍙栫墿鍙婇檮鍔犻噴鏀撅細鍐呴儴鎺ュ彛 ==============================*/
bool CommandAction_Gp_1(CommandActionContext_t *ctx);
bool CommandAction_Gp_2(CommandActionContext_t *ctx);
bool CommandAction_Gp_3(CommandActionContext_t *ctx);
bool CommandAction_Gp_1_G(CommandActionContext_t *ctx);
bool CommandAction_Gp_1_M(CommandActionContext_t *ctx);
bool CommandAction_Gp_2_G(CommandActionContext_t *ctx);
bool CommandAction_Gp_2_M(CommandActionContext_t *ctx);
bool CommandAction_Gp_3_G(CommandActionContext_t *ctx);
bool CommandAction_Gp_3_M(CommandActionContext_t *ctx);
bool CommandActionPick_Process(CommandActionContext_t *ctx, uint32_t now);
/*============================== 鍦嗙幆鍙栨斁锛氬唴閮ㄦ帴鍙?==============================*/
bool Command_Ring_Start(CommandActionContext_t *ctx, uint8_t index, Command_Pro_Gp_Mode_t mode);
bool CommandAction_Ring_1_G(CommandActionContext_t *ctx);
bool CommandAction_Ring_1_M(CommandActionContext_t *ctx);
bool CommandAction_Ring_2_G(CommandActionContext_t *ctx);
bool CommandAction_Ring_2_M(CommandActionContext_t *ctx);
bool CommandAction_Ring_3_G(CommandActionContext_t *ctx);
bool CommandAction_Ring_3_M(CommandActionContext_t *ctx);
bool Command_Gr_Start(CommandActionContext_t *ctx, uint8_t index);
bool CommandAction_Gr_1(CommandActionContext_t *ctx);
bool CommandAction_Gr_2(CommandActionContext_t *ctx);
bool CommandAction_Gr_3(CommandActionContext_t *ctx);
bool CommandActionRing_Process(CommandActionContext_t *ctx, uint32_t now);
/*============================== 鎼繍銆佸爢鍙犱笌浜ゆ帴锛氬唴閮ㄦ帴鍙?==============================*/
bool Command_Transfer_UsesTurntableSource(CommandActionContext_t *ctx);
bool Command_Transfer_UsesStackRelease(CommandActionContext_t *ctx);
bool Command_Transfer_Lift_To(const char *phase, uint32_t target);
bool Command_Transfer_Start(CommandActionContext_t *ctx,
                            Command_Pro_Transfer_Mode_t mode,
                            uint8_t source_index,
                            uint8_t target_index);
bool CommandAction_Queue_Next_Source(CommandActionContext_t *ctx,
                                     bool turntable_source,
                                     uint8_t source_index);
bool CommandAction_Set_Transfer_Source_Lift_Safe_Position(CommandActionContext_t *ctx,
                                                          uint32_t position);
bool Command_Transfer_Select_Prefetch_Dm_Target(CommandActionContext_t *ctx,
                                                bool turntable_source,
                                                uint8_t source_index);
bool Command_Transfer_Start_Prefetch(CommandActionContext_t *ctx);
bool Command_Transfer_Set_Position(CommandActionContext_t *ctx, uint8_t index, bool ring, bool gp);
bool Command_Transfer_Set_Ring_Position(CommandActionContext_t *ctx, uint8_t index);
void Command_Transfer_Set_Turntable(uint8_t slot);
bool CommandAction_Rt(CommandActionContext_t *ctx, uint8_t source_slot, uint8_t target_ring);
bool CommandAction_Rt_M(CommandActionContext_t *ctx, uint8_t source_slot, uint8_t target_ring);
bool CommandAction_Set_Travel_Handoff(CommandActionContext_t *ctx, float travel_dm_target);
bool CommandAction_Rg(CommandActionContext_t *ctx, uint8_t source_ring, uint8_t target_slot);
bool CommandAction_Rg_Final(CommandActionContext_t *ctx,
                            uint8_t source_ring,
                            uint8_t target_slot,
                            float travel_dm_target);
bool CommandActionTransfer_Process(CommandActionContext_t *ctx, uint32_t now);
/*============================== 缁勫悎缂栨帓锛氬唴閮ㄦ帴鍙?==============================*/
bool CommandAction_P1(CommandActionContext_t *ctx);
bool CommandAction_P2(CommandActionContext_t *ctx);
bool CommandAction_P3(CommandActionContext_t *ctx);
bool CommandAction_P3_Final(CommandActionContext_t *ctx, float travel_dm_target);
bool CommandAction_G1(CommandActionContext_t *ctx);
bool CommandAction_G2(CommandActionContext_t *ctx);
bool CommandAction_G3(CommandActionContext_t *ctx);
bool CommandAction_End(CommandActionContext_t *ctx);
bool CommandActionCombo_Process(CommandActionContext_t *ctx, uint32_t now);

#endif /* COMMAND_ACTION_INTERNAL_H */
