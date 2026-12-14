/* 固定点配置专项，仅电脑执行：编译真实跑图任务，验证改点、快照、原地动作及返回目标。 */
#define MAP_ROUTE_TEST_MAIN original_map_regression_main
#include "map_route_host_test.c"

/* 逐行注入理想编码器位移，不模拟真实打滑/惯性；检查实际任务读取的目标，而非只检查配置表。 */
static void execute_fixed_route(RunmapRouteId id)
{
    RunmapLeg *legs=id==RUNMAP_ROUTE_START1?runmap_route_start1:runmap_route;
    unsigned count=id==RUNMAP_ROUTE_START1?runmap_route_start1_count:runmap_route_count;
    RunmapPointId start=id==RUNMAP_ROUTE_START1?RUNMAP_POINT_START1:RUNMAP_POINT_START2;
    RunmapPoint expected[24];
    float distance[24];
    for(unsigned i=0;i<count;i++){
        expected[i]=runmap_points[legs[i].point];
        distance[i]=test_leg_distance(legs,i,start);
    }
    Xreadangle.Yaw=17;poll();Runmap_RequestStartRoute(id);update();poll();update();
    check(status().state==RUNMAP_FORWARD,"fixed-point route starts through the original fresh-feedback gate");
    /* 发车后修改所选路线的粗加工点，本轮仍应使用发车时的坐标快照。 */
    RunmapPointId proc_point=id==RUNMAP_ROUTE_START1 ? RUNMAP_POINT_PROC : RUNMAP_POINT_PROC_ROUTE2;
    RunmapPoint saved_proc=runmap_points[proc_point];
    RunmapPoint saved_center=runmap_points[RUNMAP_POINT_CENTER];
    runmap_points[proc_point].y_mm+=123;
    runmap_points[RUNMAP_POINT_CENTER].x_mm+=111;
    for(unsigned i=0;i<count;i++){
        RunmapStatus s=status();
        check(s.state==RUNMAP_FORWARD&&s.step_index==i&&
              near(s.goal_x_mm,expected[i].x_mm)&&near(s.goal_y_mm,expected[i].y_mm),
              "actual next target stays at its independent snapshotted map coordinate");
        check(near(s.target_mm,fabsf(distance[i])),"actual leg length is recalculated between fixed endpoints");
        unsigned moving_before[4];memcpy(moving_before,move_attempts,sizeof(moving_before));
        advance_axis(legs[i].axis,distance[i]);settle_stopped_pose();
        check(status().state==(legs[i].hold_ms ? RUNMAP_PAUSE : RUNMAP_TURN)&&stopped(),
              "fixed-point arrival still stops before a turn or dwell");
        if(distance[i]==0)
            check(!memcmp(moving_before,move_attempts,sizeof(moving_before)),
                  "repeated point reference retains stationary station actions without extra translation");
        if(legs[i].hold_ms){tick+=legs[i].hold_ms;update();}
        if(legs[i].turn_deg!=0){
            check(status().state==RUNMAP_TURN,"fixed-point configuration retains original turn placement");
            update();Xreadangle.Yaw=status().target_yaw_deg;update();
            check(status().state==RUNMAP_SETTLE&&stopped(),"fixed-point route verifies pose after the angle loop stops");
            settle_stopped_pose();
        }
        if(i+1<count){poll();update();}
    }
    check(status().state==RUNMAP_DONE&&stopped()&&legs[count-1].point==start,
          "HOME explicitly references the selected start point and finishes without looping");
    check(near(status().x_mm,runmap_points[start].x_mm)&&near(status().y_mm,runmap_points[start].y_mm),
          "ideal-feedback execution returns to the unchanged selected start coordinate");
    runmap_points[proc_point]=saved_proc;
    runmap_points[RUNMAP_POINT_CENTER]=saved_center;
    stop_route();
}

int main(void)
{
    RunmapPoint saved[RUNMAP_POINT_COUNT];
    float original[2][24];
    memcpy(saved,runmap_points,sizeof(saved));
    for(unsigned r=0;r<2;r++){
        RunmapLeg *legs=r?runmap_route_start1:runmap_route;
        unsigned count=r?runmap_route_start1_count:runmap_route_count;
        for(unsigned i=0;i<count;i++)
            original[r][i]=test_leg_distance(legs,i,r?RUNMAP_POINT_START1:RUNMAP_POINT_START2);
    }
    /* 临时把路线2粗加工点向北挪50mm，检验只有路线2两批进出站距离更新。 */
    runmap_points[RUNMAP_POINT_PROC_ROUTE2].y_mm += 50.0f;
    for(unsigned p=0;p<RUNMAP_POINT_COUNT;p++)
        if(p!=RUNMAP_POINT_PROC_ROUTE2)check(!memcmp(&saved[p],&runmap_points[p],sizeof(saved[p])),
            "editing one work point does not translate any other map point");
    for(unsigned r=0;r<2;r++){
        RunmapLeg *legs=r?runmap_route_start1:runmap_route;
        unsigned count=r?runmap_route_start1_count:runmap_route_count;
        RunmapPointId start=r?RUNMAP_POINT_START1:RUNMAP_POINT_START2;
        unsigned changed=0;
        for(unsigned i=0;i<count;i++){
            float d=test_leg_distance(legs,i,start);
            RunmapPointId from=i?legs[i-1].point:start;
            if(!near(d,original[r][i])){
                changed++;
                check(from==RUNMAP_POINT_PROC_ROUTE2||legs[i].point==RUNMAP_POINT_PROC_ROUTE2,
                      "only legs attached to the edited work point change length");
                check(near(fabsf(d),fabsf(original[r][i])-50),
                      "each affected incoming or outgoing longitudinal leg changes by the correct 50mm");
            }
        }
        check(changed==(r ? 0U : 4U),"route 2 changes four adjacent legs while route 1 stays unchanged");
    }
    PID_Ctrl_Init();
    execute_fixed_route(RUNMAP_ROUTE_START2);
    execute_fixed_route(RUNMAP_ROUTE_START1);
    /* 恢复配置后重新发车，验证停车目标使用新的发车快照。 */
    memcpy(runmap_points,saved,sizeof(saved));
    execute_fixed_route(RUNMAP_ROUTE_START2);
    printf("%u fixed map-point checks, %u failures; ideal software feedback only\n",checks,failures);
    return failures?1:0;
}
