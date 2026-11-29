#define _POSIX_C_SOURCE 200809L
#include "gcode_planner.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/wait.h>

static int checks, failures;
#define CHECK(condition) do { ++checks; if (!(condition)) { ++failures; fprintf(stderr,"FAIL %s:%d %s\n",__FILE__,__LINE__,#condition); } } while (0)

/* Independent scalar forward equations: no production matrix/vector helpers.
   The table inverse first undoes E about z, then A about x. */
static sg_pose independent_forward(const sg_machine *machine, const double *joint) {
    double cosine_b = cos(joint[3]), sine_b = sin(joint[3]);
    double cosine_c = cos(joint[4]), sine_c = sin(joint[4]);
    double x = joint[0], y = joint[1], z = joint[2];
    double direction_x = sine_b*cosine_c, direction_y = sine_b*sine_c, direction_z = cosine_b;
    if (machine->count == 12) { x += joint[5]-joint[8]; y += joint[6]-joint[9]; z += joint[7]; }
    x -= machine->tool_length*direction_x; y -= machine->tool_length*direction_y; z -= machine->tool_length*direction_z;
    if (machine->count == 12) {
        double cosine_e = cos(joint[11]), sine_e = sin(joint[11]);
        double cosine_a = cos(joint[10]), sine_a = sin(joint[10]);
        double first_x = cosine_e*x+sine_e*y, first_y = -sine_e*x+cosine_e*y;
        x = first_x; y = cosine_a*first_y+sine_a*z; z = -sine_a*first_y+cosine_a*z;
        first_x = cosine_e*direction_x+sine_e*direction_y;
        first_y = -sine_e*direction_x+cosine_e*direction_y;
        direction_x = first_x;
        double previous_z = direction_z;
        direction_y = cosine_a*first_y+sine_a*previous_z;
        direction_z = -sine_a*first_y+cosine_a*previous_z;
    }
    sg_pose answer = {0};
    answer.position = (sg_vector){x,y,z}; answer.direction = (sg_vector){direction_x,direction_y,direction_z};
    double columns[3][3] = {{cosine_c*cosine_b,sine_c*cosine_b,-sine_b},
        {-sine_c,cosine_c,0},{cosine_c*sine_b,sine_c*sine_b,cosine_b}};
    for (int column = 0; column < 3; ++column) {
        double frame_x = columns[column][0], frame_y = columns[column][1], frame_z = columns[column][2];
        if (machine->count==12) {
            double rotated_x = cos(joint[11])*frame_x+sin(joint[11])*frame_y;
            double rotated_y = -sin(joint[11])*frame_x+cos(joint[11])*frame_y;
            frame_x = rotated_x;
            frame_y = cos(joint[10])*rotated_y+sin(joint[10])*frame_z;
            frame_z = -sin(joint[10])*rotated_y+cos(joint[10])*frame_z;
        }
        answer.rotation.entry[0][column] = frame_x;
        answer.rotation.entry[1][column] = frame_y;
        answer.rotation.entry[2][column] = frame_z;
    }
    return answer;
}
static double distance(sg_vector first, sg_vector second) {
    return hypot(hypot(first.x-second.x,first.y-second.y),first.z-second.z);
}
static void set_initial(sg_machine *machine, const double *joint) {
    for (int axis = 0; axis < machine->count; ++axis) machine->axes[axis].initial = joint[axis];
}
static void point_from_joint(sg_toolpath *path, const sg_machine *machine, const double *joint) {
    sg_waypoint *point = &path->points[path->count++]; memset(point,0,sizeof *point);
    point->pose = independent_forward(machine,joint); point->seconds = 0.5;
    snprintf(point->object,sizeof point->object,"test-object"); snprintf(point->operation,sizeof point->operation,"test-motion");
}

static void check_forward_and_jacobian(void) {
    sg_machine machine;
    for (int count = 5; count <= 12; count += 7) {
        sg_default_machine(&machine,count);
        for (int sample = 0; sample < 80; ++sample) {
            double joint[SG_AXES] = {0};
            for (int axis = 0; axis < count; ++axis)
                joint[axis] = machine.axes[axis].rotary ? 0.7*sin(sample*0.2+axis) : 40*cos(sample*0.1+axis);
            sg_pose actual = sg_forward(&machine,joint), expected = independent_forward(&machine,joint);
            CHECK(distance(actual.position,expected.position)<1e-10);
            CHECK(distance(actual.direction,expected.direction)<1e-12);
            for (int row = 0; row < 3; ++row)
                for (int column = 0; column < 3; ++column)
                    CHECK(fabs(actual.rotation.entry[row][column]-expected.rotation.entry[row][column])<1e-12);
            if (count==5) {
                /* LinuxCNC v2.9.4 5axiskins equation parity, not execution of
                   its binary: B_linux=-B and Z_linux=Z-L, W_linux=0. */
                double linux_b_degrees = -joint[3]*180/SG_PI;
                double polar_angle = (180-linux_b_degrees)*SG_PI/180;
                double radial_x = machine.tool_length*sin(polar_angle)*cos(joint[4]);
                double radial_y = machine.tool_length*sin(polar_angle)*sin(joint[4]);
                double radial_z = machine.tool_length*cos(polar_angle);
                sg_vector linux_tip = {joint[0]+radial_x,joint[1]+radial_y,(joint[2]-machine.tool_length)+machine.tool_length+radial_z};
                CHECK(distance(actual.position,linux_tip)<1e-10);
            }
            double jacobian[6][SG_AXES]; sg_jacobian(&machine,joint,0,jacobian);
            for (int axis = 0; axis < count; ++axis) {
                double plus[SG_AXES], minus[SG_AXES]; memcpy(plus,joint,sizeof plus); memcpy(minus,joint,sizeof minus);
                double step = machine.axes[axis].rotary ? 3e-6 : 3e-4;
                plus[axis] += step; minus[axis] -= step;
                sg_pose forward = independent_forward(&machine,plus), backward = independent_forward(&machine,minus);
                double scale = machine.axes[axis].rotary ? 1 : machine.tool_length;
                CHECK(fabs(jacobian[0][axis]-(forward.position.x-backward.position.x)*scale/(2*step*machine.tool_length))<1e-7);
                CHECK(fabs(jacobian[1][axis]-(forward.position.y-backward.position.y)*scale/(2*step*machine.tool_length))<1e-7);
                CHECK(fabs(jacobian[2][axis]-(forward.position.z-backward.position.z)*scale/(2*step*machine.tool_length))<1e-7);
            }
        }
    }
    sg_default_machine(&machine,5); double joint[SG_AXES] = {0,0,130,0.4,0.2};
    CHECK(sg_analyze(&machine,joint,0,0).rank==5);
    joint[3] = 0;
    CHECK(sg_analyze(&machine,joint,0,0).rank==4);
    CHECK(sg_analyze(&machine,joint,1,0).rank==5); /* full frame has no pole rank drop */
    CHECK(sg_analyze(&machine,joint,0,0).minimum_singular_value<1e-10);
    joint[3] = 1e-8;
    sg_condition near = sg_analyze(&machine,joint,0,0);
    CHECK(near.minimum_singular_value>1e-10 && near.minimum_singular_value<1e-7);
    sg_default_machine(&machine,12); joint[3] = 0;
    CHECK(sg_analyze(&machine,joint,0,0).rank==5);
    CHECK(sg_analyze(&machine,joint,1,0).rank==6);
    joint[4] = SG_PI/2;
    CHECK(sg_analyze(&machine,joint,0,0).rank==4);
    CHECK(sg_analyze(&machine,joint,1,0).rank==5); /* genuine full F rank loss */
    joint[4] = SG_PI/2-1e-8;
    sg_condition twelve_near = sg_analyze(&machine,joint,1,0);
    CHECK(twelve_near.minimum_singular_value>1e-12 && twelve_near.minimum_singular_value<1e-7);
    joint[4] = 0.2;
    sg_pose before = sg_forward(&machine,joint);
    joint[0] += 12; joint[5] -= 12; joint[1] += 5; joint[9] += 5;
    CHECK(distance(before.position,sg_forward(&machine,joint).position)<1e-10);
    CHECK(distance(before.direction,sg_forward(&machine,joint).direction)<1e-12);
    sg_default_machine(&machine,5); memset(joint,0,sizeof joint); joint[2] = 130; joint[0] = machine.axes[0].upper;
    double desired[5] = {0.2,0,0,0,0}, velocity[SG_AXES] = {0};
    CHECK(sg_velocity_residual(&machine,joint,desired,velocity)>0.05);
    CHECK(velocity[0]<=1e-12);
    desired[0] = -0.2;
    CHECK(sg_velocity_residual(&machine,joint,desired,velocity)<1e-7);
    CHECK(velocity[0]<0);
    CHECK(sg_analyze(&machine,joint,0,1).rank<5);
}

enum replay_result {
    REPLAY_OK, REPLAY_FORMAT, REPLAY_INITIAL, REPLAY_SOURCE, REPLAY_ENDPOINT,
    REPLAY_INTERIOR, REPLAY_TIME
};

static int read_exact(FILE *input, const char *expected) {
    char line[1024];
    return fgets(line,sizeof line,input) && !strcmp(line,expected);
}

static int read_move(const char *line, int point, double *joints, double *feed) {
    int block, end = -1;
    if (sscanf(line,"N%d G1 X%lf Y%lf Z%lf B%lf C%lf F%lf%n",&block,
        &joints[0],&joints[1],&joints[2],&joints[3],&joints[4],feed,&end) != 7 ||
        end < 0 || strcmp(line+end,"\n") || block != point*10 || !isfinite(*feed) || *feed <= 0)
        return 0;
    for (int axis = 0; axis < 5; ++axis) {
        if (!isfinite(joints[axis])) return 0;
    }
    joints[3] *= SG_PI/180;
    joints[4] *= SG_PI/180;
    return 1;
}

static int endpoint_matches(const sg_machine *machine, const sg_waypoint *target,
                            const double *joints) {
    sg_pose actual = independent_forward(machine,joints);
    return distance(actual.position,target->pose.position) < 1e-7 &&
        distance(actual.direction,target->pose.direction) < 1e-8;
}

static sg_vector lerp(sg_vector first, sg_vector second, double fraction) {
    return (sg_vector){first.x+(second.x-first.x)*fraction,
        first.y+(second.y-first.y)*fraction, first.z+(second.z-first.z)*fraction};
}

/* Independent samples of the rounded, decoded joint line. The planner's
   interval certificates still own the continuous bounds between samples. */
static int sampled_corridor(const sg_machine *machine, const sg_waypoint *first,
                            const sg_waypoint *second, const double *start,
                            const double *finish) {
    for (int sample = 1; sample < 64; ++sample) {
        double fraction = sample/64.0;
        double joints[SG_AXES] = {0};
        for (int axis = 0; axis < 5; ++axis)
            joints[axis] = start[axis]+fraction*(finish[axis]-start[axis]);
        sg_vector tip = lerp(first->pose.position,second->pose.position,fraction);
        sg_vector direction = lerp(first->pose.direction,second->pose.direction,fraction);
        double norm = hypot(hypot(direction.x,direction.y),direction.z);
        if (!(norm > 0)) return 0;
        direction.x /= norm;
        direction.y /= norm;
        direction.z /= norm;
        sg_pose actual = independent_forward(machine,joints);
        if (distance(actual.position,tip) > machine->position_tolerance ||
            distance(actual.direction,direction) > machine->direction_tolerance)
            return 0;
    }
    return 1;
}

/* Peak factors for the declared rest-to-rest quintic. Read time from the
   exact inverse-time word and compare in the model's native axis units. */
static int reference_time_valid(const sg_machine *machine, const double *start,
                                const double *finish, double nominal, double feed) {
    double duration = 60/feed + 1e-8;
    if (!isfinite(duration) || duration < nominal || duration > 1e4 + 1e-8)
        return 0;
    for (int axis = 0; axis < 5; ++axis) {
        const sg_axis *limits = &machine->axes[axis];
        double displacement = fabs(finish[axis]-start[axis]);
        if (displacement*1.875/duration > limits->velocity ||
            displacement*(10/sqrt(3.0))/(duration*duration) > limits->acceleration ||
            displacement*60/(duration*duration*duration) > limits->jerk)
            return 0;
    }
    return 1;
}

static enum replay_result replay_linuxcnc(FILE *input, const sg_machine *machine,
                                          const sg_toolpath *path) {
    char line[1024], expected[1024];
    for (int comment = 0; comment < 4; ++comment) {
        if (!fgets(line,sizeof line,input) || line[0] != '(' || !strstr(line,")\n"))
            return REPLAY_FORMAT;
    }
    if (!read_exact(input,"G21 G90 G17 G40 G49 G80 G54 G61\n") || !read_exact(input,"G93\n"))
        return REPLAY_FORMAT;
    snprintf(expected,sizeof expected,"S%.10f M3\n",machine->spindle_rpm);
    if (!read_exact(input,expected)) return REPLAY_FORMAT;

    double previous[SG_AXES] = {0};
    int end = -1;
    if (!fgets(line,sizeof line,input) || sscanf(line,"(INITIAL X%lf Y%lf Z%lf B%lf C%lf%n",
        &previous[0],&previous[1],&previous[2],&previous[3],&previous[4],&end) != 5 ||
        end < 0 || strcmp(line+end," - no positioning move emitted)\n"))
        return REPLAY_INITIAL;
    previous[3] *= SG_PI/180;
    previous[4] *= SG_PI/180;
    for (int axis = 0; axis < 5; ++axis) {
        if (!isfinite(previous[axis]) || fabs(previous[axis]-machine->axes[axis].initial) > 1e-8)
            return REPLAY_INITIAL;
    }
    if (!endpoint_matches(machine,&path->points[0],previous)) return REPLAY_INITIAL;

    for (int point = 1; point < path->count; ++point) {
        const sg_waypoint *target = &path->points[point];
        snprintf(expected,sizeof expected,"(source %d %s %s %s)\n",point,
            target->object,target->operation,target->cutting?"cut":"travel");
        if (!read_exact(input,expected)) return REPLAY_SOURCE;

        double next[SG_AXES] = {0}, feed;
        if (!fgets(line,sizeof line,input) || !read_move(line,point,next,&feed))
            return REPLAY_FORMAT;
        if (!endpoint_matches(machine,target,next)) return REPLAY_ENDPOINT;
        if (!sampled_corridor(machine,&path->points[point-1],target,previous,next))
            return REPLAY_INTERIOR;
        if (!reference_time_valid(machine,previous,next,target->seconds,feed))
            return REPLAY_TIME;
        memcpy(previous,next,sizeof previous);
    }

    if (!read_exact(input,"M5\n") || !read_exact(input,"M9\n") ||
        !read_exact(input,"G94 F100\n") || !read_exact(input,"M2\n") ||
        fgetc(input) != EOF || ferror(input))
        return REPLAY_FORMAT;
    return REPLAY_OK;
}

static void check_gcode_independently(const sg_machine *machine, const sg_toolpath *path, const sg_plan *plan) {
    FILE *output = tmpfile();
    CHECK(output!=NULL);
    if (!output) return;
    sg_diagnostic diagnostic = {0};
    CHECK(!sg_write_linuxcnc(output,machine,path,plan,&diagnostic));
    rewind(output);
    CHECK(replay_linuxcnc(output,machine,path)==REPLAY_OK);
    fclose(output);
}

static void check_branches_and_paths(void) {
    sg_machine machine; sg_default_machine(&machine,5);
    sg_toolpath *path = calloc(1,sizeof *path); sg_plan *plan = malloc(sizeof *plan), *baseline = malloc(sizeof *baseline);
    CHECK(path && plan && baseline); if (!path || !plan || !baseline) goto finish;
    double joint[SG_AXES] = {0,0,130,0.05,0.3}; set_initial(&machine,joint);
    /* Keep the intended tip position fixed while crossing the pole. */
    sg_pose initial = independent_forward(&machine,joint);
    for (int point = 0; point <= 20; ++point) {
        double tilt = 0.05-0.005*point;
        joint[3] = tilt;
        joint[0] = initial.position.x+machine.tool_length*sin(tilt)*cos(0.3);
        joint[1] = initial.position.y+machine.tool_length*sin(tilt)*sin(0.3);
        joint[2] = initial.position.z+machine.tool_length*cos(tilt);
        point_from_joint(path,&machine,joint);
    }
    sg_diagnostic diagnostic = {0};
    CHECK(!sg_plan_path(&machine,path,plan,&diagnostic));
    CHECK(!sg_principal_baseline(&machine,path,baseline,&diagnostic));
    sg_metrics after = sg_measure(&machine,path,plan), before = sg_measure(&machine,path,baseline);
    CHECK(after.invalid_edges==0 && before.invalid_edges>0);
    CHECK(after.travel[4]<1e-6 && before.travel[4]>1);
    CHECK(plan->configuration[20].joint[3]<0);
    CHECK(after.minimum_singular_value<1e-9);
    for (int axis = 0; axis < machine.count; ++axis) {
        CHECK(after.maximum_velocity[axis]<=machine.axes[axis].velocity+1e-7);
        CHECK(after.maximum_acceleration[axis]<=machine.axes[axis].acceleration+1e-7);
        CHECK(after.maximum_jerk[axis]<=machine.axes[axis].jerk+1e-7);
    }
    check_gcode_independently(&machine,path,plan);
    sg_configuration candidates[SG_CANDIDATES];
    int count = sg_inverse_candidates(&machine,path,1,candidates,&diagnostic), positives = 0, negatives = 0;
    for (int candidate = 0; candidate < count; ++candidate) {
        positives += candidates[candidate].branch==1; negatives += candidates[candidate].branch==-1;
        sg_pose pose = independent_forward(&machine,candidates[candidate].joint);
        CHECK(distance(pose.position,path->points[1].pose.position)<1e-7);
        CHECK(distance(pose.direction,path->points[1].pose.direction)<1e-8);
    }
    CHECK(positives && negatives); /* two disconnected regular task branches */
    /* An explicitly provided duplicate pole waypoint leaves a free rotary
       coordinate. Nearest-point greedy selection chooses C=0 and then fails;
       the full-path search uses that existing waypoint to select C=-60. */
    path->count = 0; sg_default_machine(&machine,5);
    memset(joint,0,sizeof joint); joint[2] = 130;
    point_from_joint(path,&machine,joint); point_from_joint(path,&machine,joint);
    for (int point = 1; point <= 12; ++point) {
        joint[3] = 0.02*point; joint[4] = 120*SG_PI/180;
        joint[0] = 80*sin(joint[3])*cos(joint[4]); joint[1] = 80*sin(joint[3])*sin(joint[4]); joint[2] = 50+80*cos(joint[3]);
        point_from_joint(path,&machine,joint);
    }
    CHECK(!sg_plan_path(&machine,path,plan,&diagnostic));
    CHECK(fabs(plan->configuration[1].joint[4]+SG_PI/3)<1e-8);
    CHECK(plan->configuration[2].joint[3]<0);
    double greedy_start[SG_AXES] = {0,0,130};
    count = sg_inverse_candidates(&machine,path,2,candidates,&diagnostic);
    int greedy_continuations = 0;
    for (int candidate = 0; candidate < count; ++candidate)
        greedy_continuations += sg_edge_valid(&machine,&path->points[1],&path->points[2],greedy_start,candidates[candidate].joint,NULL);
    CHECK(greedy_continuations==0);
    CHECK(plan->count==path->count);
    /* The asymmetric housing distinguishes IK branches even when an
       axisymmetric cutter's tip and direction agree. */
    path->count = 0; sg_default_machine(&machine,5);
    memset(joint,0,sizeof joint); joint[3] = 0.4; joint[0] = 80*sin(0.4); joint[2] = 50+80*cos(0.4);
    point_from_joint(path,&machine,joint); point_from_joint(path,&machine,joint);
    machine.obstacle_count = 1;
    machine.obstacles[0] = (sg_sphere){{joint[0]+10*cos(0.4),0,joint[2]-10*sin(0.4)},1};
    CHECK(!sg_configuration_valid(&machine,joint));
    count = sg_inverse_candidates(&machine,path,1,candidates,&diagnostic);
    positives = negatives = 0;
    for (int candidate = 0; candidate < count; ++candidate) {
        positives += candidates[candidate].branch==1; negatives += candidates[candidate].branch==-1;
    }
    CHECK(!positives && negatives);
    path->count = 0;
    sg_default_machine(&machine,5);
    for (int point = 0; point <= 30; ++point) {
        joint[3] = 0.3; joint[4] = (170+point)*SG_PI/180;
        joint[0] = 80*sin(0.3)*cos(joint[4]); joint[1] = 80*sin(0.3)*sin(joint[4]); joint[2] = 50+80*cos(0.3);
        if (!point) set_initial(&machine,joint);
        point_from_joint(path,&machine,joint);
    }
    CHECK(!sg_plan_path(&machine,path,plan,&diagnostic));
    CHECK(fabs(plan->configuration[30].joint[4]-200*SG_PI/180)<1e-8);
    CHECK(!sg_principal_baseline(&machine,path,baseline,&diagnostic));
    CHECK(sg_measure(&machine,path,baseline).invalid_edges>0);
    check_gcode_independently(&machine,path,plan);
    path->points[1].pose.position.x = 10000;
    CHECK(sg_plan_path(&machine,path,plan,&diagnostic)==SG_UNREACHABLE);
    path->count = 0; sg_default_machine(&machine,5);
    memset(joint,0,sizeof joint); joint[0] = -10; joint[2] = 130; set_initial(&machine,joint); point_from_joint(path,&machine,joint);
    joint[0] = 10; point_from_joint(path,&machine,joint);
    machine.obstacle_count = 1; machine.obstacles[0] = (sg_sphere){{0,0,50},2};
    CHECK(sg_configuration_valid(&machine,(double[SG_AXES]){-10,0,130}));
    CHECK(sg_configuration_valid(&machine,joint));
    CHECK(sg_plan_path(&machine,path,plan,&diagnostic)==SG_NO_CONTINUATION); /* interior collision */
    path->count = 0; sg_default_machine(&machine,12);
    machine.axes[0].lower = -10; machine.axes[0].upper = 10;
    memset(joint,0,sizeof joint); joint[2] = 130; point_from_joint(path,&machine,joint);
    for (int point = 1; point <= 10; ++point) {
        joint[0] = 4*point; point_from_joint(path,&machine,joint);
    }
    CHECK(!sg_plan_path(&machine,path,plan,&diagnostic));
    CHECK(fabs(plan->configuration[10].joint[0])<=10+1e-8);
    CHECK(fabs(plan->configuration[10].joint[5])>1);
    for (int point = 0; point < plan->count; ++point)
        CHECK(distance(independent_forward(&machine,plan->configuration[point].joint).position,path->points[point].pose.position)<1e-7);
    /* A fixed obstruction at the conventional nose endpoint blocks head5.
       Moving the workpiece while allocating the second carriage keeps the
       same relative tool path clear in hybrid12. */
    machine.housing_offset = 5;
    machine.obstacle_count = 1; machine.obstacles[0] = (sg_sphere){{40,0,130},1};
    CHECK(!sg_plan_path(&machine,path,plan,&diagnostic));
    sg_machine fixed_workpiece; sg_default_machine(&fixed_workpiece,5);
    fixed_workpiece.housing_offset = 5;
    fixed_workpiece.obstacle_count = 1; fixed_workpiece.obstacles[0] = machine.obstacles[0];
    CHECK(sg_plan_path(&fixed_workpiece,path,baseline,&diagnostic)==SG_UNREACHABLE);
    FILE *output = tmpfile(); CHECK(output!=NULL);
    if (output) { CHECK(sg_write_linuxcnc(output,&machine,path,plan,&diagnostic)==SG_DIALECT); CHECK(ftell(output)==0); fclose(output); }
finish:
    free(path); free(plan); free(baseline);
}

static void check_parsers_and_refusal(void) {
    sg_toolpath *path = malloc(sizeof *path); sg_machine machine; sg_diagnostic diagnostic = {0};
    CHECK(path!=NULL); if (!path) return;
    const char *invalid[] = {
        "toolpath mm-unit-vector-v1\na b cut 1 nan 0 0 0 0 1\na b cut 1 0 0 0 0 0 1\n",
        "toolpath mm-unit-vector-v1\na b cut 1 0 0 0 0 0 2\na b cut 1 0 0 0 0 0 1\n",
        "toolpath inches\na b cut 1 0 0 0 0 0 1\na b cut 1 0 0 0 0 0 1\n",
        "toolpath mm-unit-vector-v1\na b cut 0 0 0 0 0 0 1\na b cut 1 0 0 0 0 0 1\n",
        "toolpath mm-unit-vector-v1\na (M3) cut 1 0 0 0 0 0 1\na b cut 1 0 0 0 0 0 1\n"
    };
    for (size_t test = 0; test < sizeof invalid/sizeof *invalid; ++test) {
        FILE *input = tmpfile(); CHECK(input!=NULL); if (!input) continue;
        fputs(invalid[test],input); rewind(input); CHECK(sg_read_toolpath(input,path,&diagnostic)==SG_INPUT); fclose(input);
    }
    FILE *input = tmpfile(); CHECK(input!=NULL);
    if (input) { fputs("machine head5 mm-radians-v1\naxis X linear -1 1 1 1 1 0\naxis X linear -1 1 1 1 1 0\n",input); rewind(input); CHECK(sg_read_machine(input,&machine,&diagnostic)==SG_INPUT); fclose(input); }
    /* Exercise the real CLI with a nonzero process exit and preserved output. */
    char folder[] = "/tmp/gcode-refusal-XXXXXX";
    CHECK(mkdtemp(folder)!=NULL);
    char source[256], destination[256]; snprintf(source,sizeof source,"%s/input.sg",folder); snprintf(destination,sizeof destination,"%s/output.ngc",folder);
    input = fopen(source,"w"); CHECK(input!=NULL);
    if (input) { fputs("toolpath mm-unit-vector-v1\na initial travel 1 0 0 50 0 0 1\na impossible cut 1 10000 0 50 0 0 1\n",input); fclose(input); }
    FILE *output = fopen(destination,"w"); CHECK(output!=NULL); if (output) { fputs("KEEP\n",output); fclose(output); }
    pid_t child = fork(); CHECK(child>=0);
    if (!child) { execl("./build/gcode-plan","gcode-plan","linuxcnc","examples/pneumatic-fitting/machine.sg",source,destination,(char *)NULL); _exit(127); }
    if (child>0) { int status = 0; CHECK(waitpid(child,&status,0)==child); CHECK(WIFEXITED(status) && WEXITSTATUS(status)==SG_UNREACHABLE); }
    output = fopen(destination,"r"); CHECK(output!=NULL);
    if (output) { char buffer[32]; CHECK(fgets(buffer,sizeof buffer,output)!=NULL && !strcmp(buffer,"KEEP\n")); fclose(output); }
    unlink(source); unlink(destination); rmdir(folder); free(path);
}

/* The retained negative example contains only commented motions after M2.
   Compare the same endpoint poses against the continuous output, then check
   the exact edges where these different joint lines leave the corridor. */
static void check_baseline_independently(FILE *input, const sg_machine *machine,
                                        const sg_toolpath *path,
                                        const int *bad_points, int bad_count) {
    CHECK(read_exact(input,"(FAILED PRINCIPAL BASELINE - diagnostic G-code listing only)\n"));
    CHECK(read_exact(input,"M2\n"));
    CHECK(read_exact(input,"(G21 G90 G17 G40 G49 G80 G54 G61 G93)\n"));
    double previous[SG_AXES] = {0};
    for (int axis = 0; axis < 5; ++axis) previous[axis] = machine->axes[axis].initial;
    char line[1024], source[1024];
    int failures_found = 0;
    for (int point = 1; point < path->count; ++point) {
        const sg_waypoint *target = &path->points[point];
        snprintf(source,sizeof source,"(source %d %s %s)\n",point,target->object,target->operation);
        int source_matches = read_exact(input,source);
        CHECK(source_matches);
        if (!source_matches) return;
        int parenthesized = fgets(line,sizeof line,input) && line[0]=='(';
        char *ending = parenthesized ? strrchr(line,')') : NULL;
        CHECK(ending && !strcmp(ending,")\n"));
        if (!ending || strcmp(ending,")\n")) return;
        strcpy(ending,"\n");
        double next[SG_AXES] = {0}, feed;
        int parsed = read_move(line+1,point,next,&feed);
        CHECK(parsed);
        if (!parsed) return;
        CHECK(endpoint_matches(machine,target,next));
        if (!sampled_corridor(machine,&path->points[point-1],target,previous,next)) {
            CHECK(failures_found < bad_count && point == bad_points[failures_found]);
            ++failures_found;
        }
        memcpy(previous,next,sizeof previous);
    }
    CHECK(failures_found == bad_count);
    CHECK(fgetc(input)==EOF && !ferror(input));
}

static void check_replay_refusals(FILE *retained, const sg_machine *machine,
                                  const sg_toolpath *path) {
    const struct {
        const char *prefix, *replacement;
        enum replay_result result;
    } controls[] = {
        {"(INITIAL ", "(INITIAL X1.0000000000 Y0.0000000000 Z130.0000000000 B0.0000000000 C0.0000000000 - no positioning move emitted)\n",
            REPLAY_INITIAL},
        {"(source 1 ", "(source 1 tee-fitting wrong-operation travel)\n", REPLAY_SOURCE},
        {"N10 ", "N10 G1 X1.1635118121 Y0.0000000000 Z129.9915385542 B0.8333333333 C0.0000000000 F6000.0000000000\n",
            REPLAY_TIME},
    };
    for (size_t control = 0; control < sizeof controls/sizeof *controls; ++control) {
        FILE *mutation = tmpfile();
        CHECK(mutation != NULL);
        if (!mutation) return;
        rewind(retained);
        char line[1024];
        int replacements = 0;
        while (fgets(line,sizeof line,retained)) {
            if (!strncmp(line,controls[control].prefix,strlen(controls[control].prefix))) {
                fputs(controls[control].replacement,mutation);
                ++replacements;
            } else {
                fputs(line,mutation);
            }
        }
        CHECK(replacements == 1 && !ferror(retained) && !ferror(mutation));
        rewind(mutation);
        CHECK(replay_linuxcnc(mutation,machine,path) == controls[control].result);
        fclose(mutation);
    }
}

static void check_primary_examples(void) {
    const char *directories[] = {"examples/pneumatic-fitting", "examples/twisted-surface"};
    sg_toolpath *path = malloc(sizeof *path); sg_plan *plan = malloc(sizeof *plan);
    CHECK(path && plan); if (!path || !plan) { free(path); free(plan); return; }
    for (int example = 0; example < 2; ++example) {
        char filename[256]; sg_machine machine; sg_diagnostic diagnostic = {0};
        snprintf(filename,sizeof filename,"%s/machine.sg",directories[example]); FILE *input = fopen(filename,"r");
        CHECK(input!=NULL); if (!input) continue;
        CHECK(!sg_read_machine(input,&machine,&diagnostic)); fclose(input);
        snprintf(filename,sizeof filename,"%s/toolpath.sg",directories[example]); input = fopen(filename,"r");
        CHECK(input!=NULL); if (!input) continue;
        CHECK(!sg_read_toolpath(input,path,&diagnostic)); fclose(input);
        CHECK(!sg_plan_path(&machine,path,plan,&diagnostic));
        for (int point = 0; point < plan->count; ++point) {
            sg_pose pose = independent_forward(&machine,plan->configuration[point].joint);
            CHECK(distance(pose.position,path->points[point].pose.position)<1e-7);
            CHECK(distance(pose.direction,path->points[point].pose.direction)<1e-8);
        }
        check_gcode_independently(&machine,path,plan);
        snprintf(filename,sizeof filename,"%s/continuous.ngc",directories[example]);
        FILE *retained = fopen(filename,"r");
        CHECK(retained != NULL);
        if (retained) {
            CHECK(replay_linuxcnc(retained,&machine,path) == REPLAY_OK);
            if (example == 0) check_replay_refusals(retained,&machine,path);
            fclose(retained);
        }

        snprintf(filename,sizeof filename,"%s/baseline-diagnostic.ngc",directories[example]);
        FILE *baseline = fopen(filename,"r");
        CHECK(baseline != NULL);
        if (baseline) {
            const int fitting_edges[] = {364,403};
            const int surface_edges[] = {21};
            if (example == 0)
                check_baseline_independently(baseline,&machine,path,fitting_edges,2);
            else
                check_baseline_independently(baseline,&machine,path,surface_edges,1);
            fclose(baseline);
        }
    }
    free(path); free(plan);
}

int main(void) {
    check_forward_and_jacobian(); check_branches_and_paths(); check_parsers_and_refusal(); check_primary_examples();
    printf("%s %d independent checks, %d failures\n",failures?"FAIL":"PASS",checks,failures);
    return failures ? 1 : 0;
}
