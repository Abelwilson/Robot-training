MODULE RobotApi
    ! The only RAPID code of the student library. Loaded by  python -m robot_api.setup;
    ! students never need to open or change it.
    !
    ! How Python and this program talk (a handshake):
    !   1. Python writes the parameters of a command into the PERS variables below
    !   2. Python writes cmd, then req_id := req_id + 1
    !   3. This program sees req_id change, runs the command, writes the results,
    !      then sets ack_id := req_id
    !   4. Python waits until ack_id = req_id and reads the results

    ! --- handshake ---
    PERS num req_id:=0;
    PERS num ack_id:=0;
    PERS num cmd:=0;         ! 0 = nothing (connection test), 1 = timed move,
                             ! 2 = forward kinematics, 3 = reachability
    PERS num status:=0;      ! 0 = ok, otherwise the RAPID error number

    ! --- command 1: timed move (written by Python) ---
    PERS jointtarget jt_start:=[[0,0,0,0,30,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
    PERS jointtarget jt_end:=[[0,0,0,0,30,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
    PERS speeddata move_speed:=[1000,500,5000,1000];
    ! the tool the robot carries during the moves: no tool offset; its load (mass, centre of
    ! gravity) changes how fast the robot can accelerate. Default = the load of tool0.
    PERS tooldata move_tool:=[TRUE,[[0,0,0],[1,0,0,0]],[0.001,[0,0,0.001],[1,0,0,0],0,0,0]];
    ! --- command 1: results (read by Python) ---
    PERS num t_move:=0;      ! time of the move jt_start -> jt_end [s], -1 on error
    PERS robtarget p_start:=[[0,0,0],[1,0,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
    PERS robtarget p_end:=[[0,0,0],[1,0,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];

    ! --- commands 2 and 3 (written by Python) ---
    PERS tooldata api_tool:=[TRUE,[[0,0,0],[1,0,0,0]],[1,[0,0,1],[1,0,0,0],0,0,0]];
    PERS jointtarget jt_query:=[[0,0,0,0,30,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
    PERS robtarget rt_query:=[[500,0,500],[0,0,1,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
    ! --- commands 2 and 3: results (read by Python) ---
    PERS robtarget rt_result:=[[0,0,0],[1,0,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
    PERS num reach_mask:=0;  ! bit k set = reachable with arm configuration k; 0 = not reachable
    PERS jointtarget jt_result:=[[0,0,0,0,30,0],[9E9,9E9,9E9,9E9,9E9,9E9]];

    VAR clock clk;

    PROC main()
        WHILE TRUE DO
            ! 0.04 s is the fastest poll rate WaitUntil allows (default 0.1 s)
            WaitUntil req_id<>ack_id\PollRate:=0.04;
            status:=0;
            TEST cmd
            CASE 0:
                ! nothing: used to test the connection
            CASE 1:
                TimedMove;
            CASE 2:
                ForwardKinematics;
            CASE 3:
                Reachability;
            DEFAULT:
                status:=-1;
            ENDTEST
            ack_id:=req_id;
        ENDWHILE
    ENDPROC

    ! Command 1: go to jt_start (not timed), then time the move to jt_end.
    ! Both moves end in 'fine': the robot stands still at both ends.
    PROC TimedMove()
        t_move:=-1;
        MoveAbsJ jt_start,v1000,fine,move_tool;
        p_start:=CalcRobT(jt_start,move_tool);
        p_end:=CalcRobT(jt_end,move_tool);
        ClkReset clk;
        ClkStart clk;
        MoveAbsJ jt_end,move_speed,fine,move_tool;
        ClkStop clk;
        t_move:=ClkRead(clk\HighRes);
    ERROR
        status:=ERRNO;
        t_move:=-1;
        SkipWarn;
        RETURN;
    ENDPROC

    ! Command 2: TCP pose of the joint angles jt_query, for the tool api_tool
    PROC ForwardKinematics()
        rt_result:=CalcRobT(jt_query,api_tool\WObj:=wobj0);
    ERROR
        status:=ERRNO;
        SkipWarn;
        RETURN;
    ENDPROC

    ! Command 3: can the robot reach rt_query with the tool api_tool? The robot does not move.
    ! A pose can often be reached in several arm configurations (cfx 0-7), so all 8 are tried.
    ! cf4 = cf6 = 0 always gives axis 4/6 values inside the limits; axis 1 needs cf1 = -1
    ! and, if that fails, cf1 = 0. status = 0 if reachable, else 1145 (out of reach) or
    ! 1075 (a joint would pass its limit).
    PROC Reachability()
        VAR robtarget rt;
        VAR jointtarget jt_k;
        VAR num bit:=1;
        VAR num e;
        VAR num err:=0;

        reach_mask:=0;
        rt:=rt_query;
        ! CalcJointT stops the program (cannot be caught) if the quaternion is not normalised
        rt.rot:=NOrient(rt.rot);
        rt.robconf:=[0,0,0,0];
        FOR k FROM 0 TO 7 DO
            rt.robconf.cfx:=k;
            rt.robconf.cf1:=-1;
            e:=TryCalcJointT(rt,jt_k);
            IF e<>0 THEN
                rt.robconf.cf1:=0;
                e:=TryCalcJointT(rt,jt_k);
            ENDIF
            IF e=0 THEN
                IF reach_mask=0 jt_result:=jt_k;
                reach_mask:=reach_mask+bit;
            ELSEIF err=0 OR e<err THEN
                ! keep 1075 (joint limit) over 1145 (out of reach)
                err:=e;
            ENDIF
            bit:=bit*2;
        ENDFOR
        IF reach_mask>0 err:=0;
        status:=err;
    ENDPROC

    ! Inverse kinematics of one robtarget: 0 if it has a solution, else the error number
    FUNC num TryCalcJointT(robtarget rt,INOUT jointtarget jt)
        jt:=CalcJointT(rt,api_tool\WObj:=wobj0);
        RETURN 0;
    ERROR
        SkipWarn;
        RETURN ERRNO;
    ENDFUNC
ENDMODULE
