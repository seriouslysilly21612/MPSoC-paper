/*****************************************************************************
*	Name: Indy7Ctrl.cpp
*	Description: The controller of the Indy7. See Indy7Ctrl.h.
*****************************************************************************/
#include "Indy7Ctrl.h"
#include "Arch.h"
#include "base/MallocCount.h"
#include "CallTiming.h"
#include "ipc/FwCfg.h"
#include "obs/ObsContract.h"
#include "shadow/ControlCycle.h"
#include "shadow/ModelCode.h"
#include "shadow/ShadowControl.h"
#include "shadow/ShadowParams.h"
#include "shadow/ShadowTask.h"

#include <rbdl/addons/urdfreader/urdfreader.h>

#include <cmath>
#include <cstring>
#include <ctime>
#include <sys/stat.h>
#include <sys/utsname.h>

// the tasks, in the order of the cfg ([RT_TASKS]): TaskEtherCAT.cpp,
// TaskTrajectory.cpp, TaskDynamics.cpp, and the keyboard below
void proc_ethercat_control(void* apRobot);
void proc_control_task(void* apRobot);
void proc_keyboard_control(void* apRobot);
void proc_planner_task(void* apRobot);

namespace {
/* the first releases come this long after the tasks are created */
const RTTIME GRID_LEAD_NS = 100000000ULL;
}

/****************************************************************************/
CRobotIndy7::CRobotIndy7(CConfig* apConfig)
	: m_pConfig(apConfig), m_pEndTool(NULL), m_pcEcatMaster(NULL), m_pSim(NULL), m_pController(NULL),
	  m_bRTControllerEnabled(FALSE)
{
	m_strName = m_pConfig->System().strName;
}

CRobotIndy7::~CRobotIndy7()
{
	delete m_pController;
	m_pController = NULL;
	delete m_pKeyIk;
	m_pKeyIk = NULL;
	delete m_pcEcatMaster;		// releases the master if it is still requested
	m_pcEcatMaster = NULL;
	for (CIndy7Joint* p : m_vDrives)
		delete p;
	m_vDrives.clear();
	delete m_pEndTool;
	m_pEndTool = NULL;
	for (CSimJoint* p : m_vSimJoints)
		delete p;
	m_vSimJoints.clear();
	m_vJoints.clear();
	// the simulated R5 before the arm it steps
	if (m_pSimR5 != NULL)
		m_pSimR5->Stop();
	delete m_pSimR5;
	m_pSimR5 = NULL;
	delete m_pSimShadow;		// after the thread that ran it
	m_pSimShadow = NULL;
	delete m_pSimControl;
	m_pSimControl = NULL;
	delete m_pS2;
	m_pS2 = NULL;
	delete m_pFollow;
	m_pFollow = NULL;
	delete m_pShadow;
	m_pShadow = NULL;
	for (CR5Joint* p : m_vR5Joints)
		delete p;
	m_vR5Joints.clear();
	delete m_pLink;
	m_pLink = NULL;
	delete m_pSim;
	m_pSim = NULL;
}

/* the slaves of a list ([AXISn] of the configuration, or of -B FILE): a
 * joint drive (SLAVE_TYPE=0) in cyclic synchronous torque mode with positive
 * conversions, or an end tool (1); the counts of both */
static BOOL CheckSlaveList(const VEC_ECAT_SLAVE_CONF& avSl, const char* apcWhere, int& anDrives, int& anTools)
{
	BOOL bOk = TRUE;
	anDrives = 0;
	anTools = 0;
	for (size_t n = 0; n < avSl.size(); n++)
	{
		const ST_CONFIG_ECAT_SLAVE& s = avSl[n];
		if (s.nSlaveType == 1)
		{
			anTools++;
			continue;
		}
		if (s.nSlaveType != 0)
		{
			DBG_LOG_ERROR("(CRobotIndy7) %s[AXIS%u] SLAVE_TYPE=%d: 0 (joint drive) or 1 (end tool)", apcWhere,
			              (unsigned)n, (int)s.nSlaveType);
			bOk = FALSE;
			continue;
		}
		anDrives++;
		if (s.nDriveMode != CIndy7Joint::MODE_CYCLIC_TORQUE)
		{
			DBG_LOG_ERROR("(CRobotIndy7) %s[AXIS%u] DRIVE_MODE=%d: the controller runs the drives in cyclic "
			              "synchronous torque mode (10)", apcWhere, (unsigned)n, (int)s.nDriveMode);
			bOk = FALSE;
		}
		if (!(s.dEncResolution > 0.0 && s.dGearRatio > 0.0 && s.dTransRatio > 0.0 && s.dTorqueConstant > 0.0 &&
		      s.dCurrentRatio > 0.0 && s.dTorLimitU > 0.0))
		{
			DBG_LOG_ERROR("(CRobotIndy7) %s[AXIS%u] ENCODER_RESOLUTION, GEAR_RATIO, TRANSMISSION_RATIO, "
			              "TORQUE_CONSTANT, CURRENT_RATIO and TORQUE_LIMIT_U must be positive", apcWhere, (unsigned)n);
			bOk = FALSE;
		}
	}
	return bOk;
}

/* the values that the controller relies on, before anything starts */
BOOL
CRobotIndy7::CheckConfig()
{
	const ST_CONFIG_SYSTEM& stSys = m_pConfig->System();
	const ST_CONFIG_ECAT_MASTER& stM = m_pConfig->Master();
	const VEC_TASK_CONF& vT = m_pConfig->Tasks();
	BOOL bOk = TRUE;
	if (stSys.nRobotAxis != CHighLevelRT::DOF)
	{
		DBG_LOG_ERROR("(CRobotIndy7) ROBOT_DOF=%d: the Indy7 has %d joints", (int)stSys.nRobotAxis,
		              (int)CHighLevelRT::DOF);
		bOk = FALSE;
	}
	if (stSys.strURDFPath.empty())
	{
		DBG_LOG_ERROR("(CRobotIndy7) URDF_PATH is missing in [SYSTEM]");
		bOk = FALSE;
	}
	int nDrives = 0, nTools = 0;
	if (FALSE == CheckSlaveList(m_pConfig->Slaves(), "", nDrives, nTools))
		bOk = FALSE;
	if (nDrives != stSys.nRobotAxis || nTools > 1)
	{
		DBG_LOG_ERROR("(CRobotIndy7) [ECAT_MASTER] SLAVENUMBER=%d: %d joint drives and %d end tools, %d and at "
		              "most 1 expected", (int)stM.nNoOfSlaves, nDrives, nTools, (int)stSys.nRobotAxis);
		bOk = FALSE;
	}
	// -B FILE (with -b): the bus is the list of FILE; the arm, its joints and
	// their torque limits stay those of [AXIS0].. of the configuration
	if (!m_pConfig->BusPath().empty())
	{
		const char* pcBus = m_pConfig->BusPath().c_str();
		int nBusDrives = 0, nBusTools = 0;
		if (!m_bHybridBus)
		{
			DBG_LOG_ERROR("(CRobotIndy7) -B %s: only with -b", pcBus);
			bOk = FALSE;
		}
		if (FALSE == CheckSlaveList(m_pConfig->BusSlaves(), "-B: ", nBusDrives, nBusTools))
			bOk = FALSE;
		if (nBusDrives < 1 || nBusTools > 1)
		{
			DBG_LOG_ERROR("(CRobotIndy7) -B %s: %d joint drives and %d end tools, at least 1 and at most 1 "
			              "expected", pcBus, nBusDrives, nBusTools);
			bOk = FALSE;
		}
	}
	if ((int)vT.size() != N_CFG_TASKS)
	{
		DBG_LOG_ERROR("(CRobotIndy7) [RT_TASKS] NO_OF_TASKS=%d: the controller has %d tasks (EtherCAT, "
		              "control, keyboard)", (int)vT.size(), (int)N_CFG_TASKS);
		return FALSE;
	}
	if (vT[1].nPriority < 2)
	{
		DBG_LOG_ERROR("(CRobotIndy7) [TASK1] PRIORITY=%d: at least 2, the planner task takes the priority below it",
		              (int)vT[1].nPriority);
		bOk = FALSE;
	}
	for (int n = 0; n < 2; n++)
	{
		if (!vT[n].bEnabled || vT[n].nPeriod <= 0 || vT[n].nPeriod != stM.nCycleTime)
		{
			DBG_LOG_ERROR("(CRobotIndy7) [TASK%d] must be enabled with TASK_PERIOD = CYCLE_TIME of [ECAT_MASTER] "
			              "(%d ns)", n, (int)stM.nCycleTime);
			bOk = FALSE;
		}
		if (n > 0 && vT[n].nPriority >= vT[n - 1].nPriority)
		{
			DBG_LOG_ERROR("(CRobotIndy7) the priority of TASK1 must be below that of TASK0 (the order of the "
			              "pipeline within a period)");
			bOk = FALSE;
		}
	}
	if (!vT[2].bEnabled || vT[2].nPeriod != 0)
	{
		DBG_LOG_ERROR("(CRobotIndy7) [TASK2] (the keyboard) must be enabled, with TASK_PERIOD=0");
		bOk = FALSE;
	}
	if (stM.nSyncMode == eSyncDc && (stM.nDcSync0Shift <= 0 || stM.nDcSync0Shift >= stM.nCycleTime))
	{
		DBG_LOG_ERROR("(CRobotIndy7) SYNC_MODE=DC: DC_SYNC0_SHIFT=%d ns must lie inside the cycle",
		              (int)stM.nDcSync0Shift);
		bOk = FALSE;
	}
	/* the slots: 64-bit atomic words without a lock (paper, Sec. II-A) */
	if (!CAtomicSlot<task_slots::ST_STATE_SLOT>::IsLockFree())
	{
		DBG_LOG_ERROR("(CRobotIndy7) 64-bit atomics are not lock-free on this processor: the slots cannot be used");
		bOk = FALSE;
	}
	return bOk;
}

BOOL
CRobotIndy7::Init()
{
	const ST_CONFIG_SYSTEM& stSys = m_pConfig->System();
	const BOOL bSim = stSys.bSim;
	if (FALSE == CheckConfig())
		return FALSE;
	if (FALSE == InitController())
	{
		DBG_LOG_ERROR("(CRobotIndy7) cannot initialize the controller");
		return FALSE;
	}
	// the high-level controller of the Trajectory task (TRACK, HOME); without
	// it the two are refused
	if (FALSE == InitTrajectory())
		return FALSE;

	// SAFETY: the step baseline of the high-level controller commands steps
	// of the reference; only the simulation (-s) may run it
	if (stSys.nHlStepBaseline != 0 && (!bSim || m_bHybridBus))
	{
		DBG_LOG_ERROR("(CRobotIndy7) HL_STEP_BASELINE=1 is refused outside the simulation (-s)");
		return FALSE;
	}
	if (stSys.nHlStepBaseline != 0)
		printf("[HL] STEP BASELINE: the IK solution is the reference, as a step (no generator, no lead bound)\n");
	// SAFETY: the fault injection ('n') makes a torque or a measured angle
	// non-finite, takes a drive out of Operation enabled, or cuts the power
	// of the drives; only the simulation (-s) may have it. And -b with
	// --arch S2: the arm of the R5's control task is then the one simulated
	// here, the fault is one of that arm, and the drives of the bus stay off
	// whatever that controller does (rpu_work/r5_freertos/src/control_link.c)
	if (stSys.nSimFaultJoint != 0)
	{
		if (!bSim || (m_bHybridBus && m_nArch != arch::eS2))
		{
			DBG_LOG_ERROR("(CRobotIndy7) SIM_FAULT_JOINT=%d is refused outside the simulation (-s; -b with --arch S2)",
			              (int)stSys.nSimFaultJoint);
			return FALSE;
		}
		if (stSys.nSimFaultJoint < 0 || stSys.nSimFaultJoint > stSys.nRobotAxis || stSys.nSimFaultWhat < 0 ||
		    stSys.nSimEstopReports < 0)
		{
			DBG_LOG_ERROR("(CRobotIndy7) SIM_FAULT_JOINT=%d, SIM_FAULT_WHAT: a joint 1..%d (0: off), torque, state, "
			              "dropout or estop; SIM_ESTOP_REPORTS: sod, ready or fault", (int)stSys.nSimFaultJoint,
			              (int)stSys.nRobotAxis);
			return FALSE;
		}
		m_nSimFaultJoint = (int)stSys.nSimFaultJoint - 1;
		m_nSimFaultWhat = (int)stSys.nSimFaultWhat;
		m_bSimFaultPersist = (stSys.nSimFaultPersist != 0);
		m_nSimEstopReports = (int)stSys.nSimEstopReports;
		if (m_nSimFaultWhat == 3)
			printf("[FAULT] fault injection on 'n': the E-stop of the control box, every drive loses its power "
			       "('n' again restores it) and reports %s meanwhile\n",
			       m_nSimEstopReports == 1 ? "Ready to switch on" : m_nSimEstopReports == 2 ? "Fault" :
			       "Switch on disabled");
		else if (m_nSimFaultWhat == 2)
			printf("[FAULT] fault injection on 'n': J%d leaves Operation enabled once, with the servo on (the "
			       "drive-dropout test)\n", m_nSimFaultJoint + 1);
		else
			printf("[FAULT] fault injection on 'n': a non-finite %s of J%d, %s (the controller-fault test)\n",
			       m_nSimFaultWhat == 1 ? "measured angle" : "torque", m_nSimFaultJoint + 1,
			       m_bSimFaultPersist ? "in every cycle until 'r' switches the controller off" : "in one cycle");
	}
	// a servo on is withdrawn when it has not completed after this time
	m_nServoOnTimeoutMs = stSys.nServoOnTimeoutMs > 0 ? (int)stSys.nServoOnTimeoutMs : 2000;
	m_cCalib.SetDir(stSys.strCalibDir);

	// t_b of eq. (3), the send bound after the release (0: one period)
	const INT32 nDeadline = m_pConfig->Master().nSendDeadline;
	m_stRt.tDeadline = nDeadline > 0 ? (RTTIME)nDeadline : 0;

	// call timing of the library calls (CallTiming.h), from the environment;
	// a run with it measures the calls, not the timing of the tasks
	call_timing::Init();
	if (call_timing::g_bOn)
		printf("[RT] call timing ON (G2T_CALL_TIMING): the clock is read around the library calls of the "
		       "control law and of the high-level controller; this run measures the calls, not the timing of the tasks\n");

	// the IK of the task move ('t'): Step 2 of the high-level controller on a
	// model instance of its own, for the keyboard task, which checks the reach
	// of a position before the Trajectory task moves there
	if (m_cTraj.IsInit())
	{
		m_pKeyIk = new CHighLevelRT();
		if (FALSE == m_pKeyIk->Init(stSys.strURDFPath.c_str(), (double)m_pConfig->Tasks()[1].nPeriod * 1e-9,
		                            m_cTraj.HighLevel().GetParams()))
		{
			delete m_pKeyIk;
			m_pKeyIk = NULL;
		}
	}

	// the bridge of the camera application, the logs of the tests, the live
	// view: before the tasks use them. --arch S2: the camera side after the
	// link, as its mailbox is in the region of the R5
	const BOOL bCameraLater = (m_nArch == arch::eS2) ? TRUE : FALSE;
	if (!bCameraLater && (FALSE == InitObs() || FALSE == InitSimCamera()))
		return FALSE;
	if (!bCameraLater)
		InitBridge();
	InitJointTest();
	InitHighLevelTests();
	if (stSys.nViewPort > 0)
		m_cView.Start(stSys.nViewPort, stSys.dViewRateHz, (int)stSys.nRobotAxis);

	// the bus, or the simulated arm (with -b also the bus); --arch S1, S2: the R5 has the bus
	const BOOL bR5 = arch::OnR5(m_nArch) ? TRUE : FALSE;
	if (FALSE == (bSim ? InitSimulation() : (bR5 ? TRUE : InitEtherCAT())))
		return FALSE;
	if (bR5 && FALSE == InitR5Link())
		return FALSE;
	if (bCameraLater && (FALSE == InitObs() || FALSE == InitSimCamera()))
		return FALSE;
	if (bCameraLater)
		InitBridge();

	// -t: the log takes the first period of the EtherCAT task
	if (!m_strTimingDir.empty())
		StartTimingLog();

	if (FALSE == InitRTTasks())
		return FALSE;
	DBG_LOG_INFO("(CRobotIndy7) %s: %s%s", m_strName.c_str(),
	             m_bHybridBus ? "the bus of the robot (drives off) beside the simulated arm (-b)" :
	             bSim ? "simulation (MuJoCo in place of the bus)" : "the robot on the EtherCAT bus",
	             m_nArch == arch::eS2 ? "; the EtherCAT task and the control task on the R5 (--arch S2)" :
	             bR5 ? "; the EtherCAT task on the R5 (--arch S1)" : "");
	return TRUE;
}

// the two periodic tasks (EtherCAT, control) on one grid, the keyboard task, and the planner task, which is
// the control task once more with the priority below it: within a period it runs when the two have ended.
// The policy, priority and affinity of every task are read back by the task itself
BOOL
CRobotIndy7::InitRTTasks()
{
	const VEC_TASK_CONF& vT = m_pConfig->Tasks();
	const PTASKFCN apFcn[N_TASKS] = { &proc_ethercat_control, &proc_control_task, &proc_keyboard_control,
	                                  &proc_planner_task };
	const RTTIME tOrigin = CRtTask::GridOrigin(GRID_LEAD_NS);
	for (int n = 0; n < N_TASKS; n++)
	{
		const bool bPlanner = (n >= N_CFG_TASKS);
		const ST_CONFIG_TASK& stT = vT[bPlanner ? 1 : n];
		CRtTask::Spec stS;
		stS.strName = bPlanner ? TSTRING("Planner Task") : stT.strName;
		stS.nPriority = stT.nPriority - (bPlanner ? 1 : 0);
		stS.nCpu = stT.nCpu;
		stS.tPeriod = (RTTIME)(stT.nPeriod > 0 ? stT.nPeriod : 0);
		stS.tStartDelay = (RTTIME)(stT.nStartDelay > 0 ? stT.nStartDelay : 0);
		if (FALSE == m_aTask[n].Create(stS, tOrigin))
			return FALSE;
	}
	for (int n = 0; n < N_TASKS; n++)
	{
		if (FALSE == m_aTask[n].Start(apFcn[n], this))
		{
			// the tasks that run end after the stop; those that did not
			// start count as ended
			StopTasks();
			if (!m_aTask[0].IsStarted())
			{
				m_bEcatDone.store(true, std::memory_order_release);
				m_bEcatEnded.store(true, std::memory_order_release);
			}
			if (!m_aTask[1].IsStarted())
			{
				m_bTrajDone.store(true, std::memory_order_release);
				m_bDynDone.store(true, std::memory_order_release);
			}
			return FALSE;
		}
		m_bTasksStarted = TRUE;
	}
	/* the read-back of every task, before the first release */
	for (int nWait = 0; nWait < 1000; nWait++)
	{
		int nPending = 0;
		for (int n = 0; n < N_TASKS; n++)
			if (m_aTask[n].GetCheck() == CRtTask::eCheckPending)
				nPending++;
		if (nPending == 0)
			break;
		usleep(1000);
	}
	for (int n = 0; n < N_TASKS; n++)
		if (m_aTask[n].GetCheck() != CRtTask::eCheckOk)
		{
			DBG_LOG_ERROR("(CRobotIndy7) task '%s' does not run as requested - the controller ends",
			              m_aTask[n].GetSpec().strName.c_str());
			StopTasks();
			return FALSE;
		}
	return TRUE;
}

// SYNC_MODE=SM or DC: once the EtherCAT task has seen the bus OP, the
// synchronization type of every joint drive (main(), not real-time)
BOOL
CRobotIndy7::CheckSyncMode()
{
	if (m_pcEcatMaster == NULL || m_pcEcatMaster->GetSyncMode() == eSyncFreeRun)
		return TRUE;
	for (int nWait = 0; nWait < 10000 && !m_bBusOp.load() && !CheckStopTask(); nWait++)
		usleep(1000);
	if (CheckStopTask())
		return TRUE;
	if (!m_bBusOp.load())
	{
		fprintf(stderr, "[BUS] WARNING: the bus did not reach OP within 10 s with SYNC_MODE=%s - the controller "
		        "ends; check the drives, or use SYNC_MODE=FREE_RUN\n",
		        CConfig::SyncModeName(m_pcEcatMaster->GetSyncMode()));
		return FALSE;
	}
	if (FALSE == m_pcEcatMaster->CheckSyncInOp())
	{
		fprintf(stderr, "[BUS] WARNING: the drives do not run in SYNC_MODE=%s - the controller ends; use "
		        "SYNC_MODE=FREE_RUN\n", CConfig::SyncModeName(m_pcEcatMaster->GetSyncMode()));
		return FALSE;
	}
	return TRUE;
}

// the goal checks and the smoothing of the camera application (cfg APP_*)
CGoalFilter::Params
CRobotIndy7::AppFilter() const
{
	const ST_CONFIG_SYSTEM& stSys = m_pConfig->System();
	CGoalFilter::Params stP;
	for (int k = 0; k < 6; k++)
		stP.adBox[k] = k < (int)stSys.vAppGoalBox.size() ? stSys.vAppGoalBox[k] : 0.0;
	stP.dRMax  = stSys.dAppGoalRMax;
	stP.dFloor = stSys.dAppGoalFloor;
	stP.dHover = stSys.dAppHover;
	for (int k = 0; k < 2; k++)
		stP.adHoverXY[k] = stSys.adAppHoverXY[k];
	stP.dKappa = stSys.dAppKappa;
	stP.dGapS  = stSys.dAppGapS;
	return stP;
}

// The methods with the mailbox (--method; obs/ObsMethod.h): both sides of the
// mailbox, before the bridge and the tasks use them. The camera side
// (obs/ObsWriter.h) is called by the bridge, the control task's side
// (obs/ObsGoal.h) by the Trajectory task. The settings are those of
// [CONTRACT], which M1 does not read, with the goal checks and the smoothing
// of the application (APP_*). FALSE: a setting cannot be used.
// --arch S2 (after InitR5Link): the control task's side is the R5's, built
// from the same settings (shadow/ControlCycle.h); the mailbox is in the
// region of the R5, and its times are ticks of the system counter. The
// settings are still checked here, on a receiver that does not run.
BOOL
CRobotIndy7::InitObs()
{
	if (!obs_method::UsesMailbox(m_nMethod))
		return TRUE;
	static_assert((int)OBS_DOF == (int)CHighLevelRT::DOF, "the joints of a recorded state");
	const ST_CONFIG_SYSTEM& stSys = m_pConfig->System();
	const ST_CONFIG_CONTRACT& stC = m_pConfig->Contract();
	const char* const pcMethod = obs_method::Name(m_nMethod);
	if (!m_cTraj.IsInit())
	{
		DBG_LOG_ERROR("(CRobotIndy7) --method %s needs the high-level controller (the position of the tool tag)", pcMethod);
		return FALSE;
	}
	BOOL bOk = std::isfinite(stC.dAgeCapS) && stC.dAgeCapS > 0.0 && stC.dAgeCapS < 1e3;
	for (int m = 0; m < 2; m++)
		bOk = bOk && std::isfinite(stC.vEpsM[m]) && stC.vEpsM[m] >= 0.0;
	for (int k = 0; k < 3; k++)
		bOk = bOk && std::isfinite(stC.vTagOffset[k]);

	CObsGoal::Config stG;
	memset(&stG, 0, sizeof(stG));
	stG.stSet.policy = obs_method::Policy(m_nMethod);
	stG.stSet.ticks_per_s = 1e9;			// the times of the results and of the releases: CLOCK_MONOTONIC [ns]
	stG.stSet.period_ticks = (uint64_t)m_pConfig->Tasks()[1].nPeriod;
	stG.stSet.age_cap_ticks = bOk ? (uint64_t)std::llround(stC.dAgeCapS * 1e9) : 0;
	stG.stSet.e0 = stC.dE0M;
	stG.stSet.g = stC.dG;
	stG.stSet.eps_v = stC.dEpsV;
	stG.stSet.a_max = stC.dAMax;
	stG.stSet.eps_cal = stC.dEpsCalM;
	stG.dTolM = stC.dDeltaM;
	// The joint angles that a period receives are this many periods old at its
	// release: the simulated arm by its construction (sim/SimArm.h), the robot
	// by the same model of its drives; the age of the drives' acquisition
	// itself has not been measured (paper, Sec. III-B).
	stG.nStateAge = (int)stSys.nSimStateDelay;
	stG.stFilter = AppFilter();
	stG.dBeta = stSys.dAppBeta;
	stG.nWarmFolds = (int)stSys.nAppWarmFolds;
	stG.dWarmSpanS = stSys.dAppWarmSpanS;
	stG.dLossS = stSys.dAppLossS;
	stG.pTagAt = [](void* apArg, const float* afQ, double* adP)
	{
		CRobotIndy7* const pRobot = static_cast<CRobotIndy7*>(apArg);
		double adQ[CHighLevelRT::DOF];
		for (int i = 0; i < (int)CHighLevelRT::DOF; i++)
			adQ[i] = afQ[i];
		pRobot->m_cTraj.HighLevel().ToolPoint(adQ, pRobot->m_adTagOffset, adP);		// the IK model of the Trajectory task
	};
	stG.pTagArg = this;
	for (int k = 0; k < 3; k++)
		m_adTagOffset[k] = stC.vTagOffset[k];
	if (!bOk || !m_obsGoal.Init(&m_obsBox, stG, &m_appGoalSlot))
	{
		DBG_LOG_ERROR("(CRobotIndy7) --method %s: [CONTRACT] cannot be used. DELTA_MM above 0; AGE_CAP_MS above 0 and "
		              "below %d periods; E0_MM, G, EPS_V_MPS, A_MAX_MPS2, EPS_CAL_MM and EPS_M_MM not negative; "
		              "SIM_STATE_DELAY_STEPS 0..%d", pcMethod, (int)OBS_STATES - 3, (int)CObsGoal::MAX_STATE_AGE);
		return FALSE;
	}
	const bool bR5 = (m_nArch == arch::eS2);
	if (stSys.nAppObsSlots < 1 || stSys.nAppObsSlots > (int)OBS_SLOTS)
	{
		DBG_LOG_ERROR("(CRobotIndy7) APP_OBS_SLOTS %d: the slots of the mailbox in use, 1 to %d", (int)stSys.nAppObsSlots,
		              (int)OBS_SLOTS);
		return FALSE;
	}
	CObsWriter::Config stW = { stC.dAgeCapS, { (float)stC.vEpsM[0], (float)stC.vEpsM[1] } };
	stW.uSlots = (unsigned)stSys.nAppObsSlots;
	volatile obs_mailbox_t* pBox = &m_obsBox;
	if (bR5)
	{
		volatile uint32_t* const pRegion = m_pLink->Region();
		pBox = (volatile obs_mailbox_t*)(pRegion + OBS_OFF_MAILBOX / 4u);
		m_pObsStatusR5 = (volatile obs_status_region_t*)(pRegion + OBS_OFF_STATUS / 4u);
		m_pObsRingR5 = (volatile obs_ring_t*)(pRegion + OBS_OFF_RING / 4u);
		stW.pTicks = &link_clock::Ticks;
		stW.uTicksPerS = link_clock::TicksPerSecond();
		m_cObsClock.Sample();
	}
	m_obsWriter.Init(pBox, stW);
	m_uContractCrc = ObsContractCrc(stC);
	obs_recent_max_start(&m_stObsResponse, (uint32_t)(1000000000LL / m_pConfig->Tasks()[1].nPeriod));		// 1 s of periods
	obs_status_start(&m_obsStatus);

	CObsLog::Meta& stM = m_stObsMeta;
	snprintf(stM.acMethod, sizeof(stM.acMethod), "%s", pcMethod);
	stM.bSim = stSys.bSim;
	stM.stSet = stG.stSet;
	if (bR5)		// the times of the entries are the R5's (CControlCycle::SetObsLink)
	{
		const double dTps = (double)link_clock::TicksPerSecond();
		stM.stSet.ticks_per_s = dTps;
		stM.stSet.period_ticks = (uint64_t)std::llround((double)m_pConfig->Tasks()[1].nPeriod * 1e-9 * dTps);
		stM.stSet.age_cap_ticks = (uint64_t)std::llround(stC.dAgeCapS * dTps);
	}
	stM.dTolM = stG.dTolM;
	stM.nStateAge = stG.nStateAge;
	stM.dKappa = stG.stFilter.dKappa;
	stM.dBeta = stG.dBeta;
	stM.nWarmFolds = stG.nWarmFolds;
	stM.dWarmSpanS = stG.dWarmSpanS;
	for (int k = 0; k < 3; k++)
		stM.adTagOffset[k] = m_adTagOffset[k];
	printf("[APP] method %s: the camera results go through the mailbox%s (%d of its %d slots); the control task uses "
	       "one for at most %.0f ms after its capture%s\n", pcMethod, bR5 ? " to the R5" : "", (int)stSys.nAppObsSlots,
	       (int)OBS_SLOTS, stC.dAgeCapS * 1e3,
	       stG.stSet.policy == OBS_CONTRACT ? ", with the joint angles of the capture and the error bound of eq. (7)" :
	       ", with the joint angles of its arrival");
	if (stG.stSet.policy == OBS_CONTRACT)
		printf("[APP] error bound: %.1f mm + %.2f x (%.1f | %.1f mm + %.3f m/s x age + %.3f m/s^2 x age^2 / 2 + %.1f mm) "
		       "within %.1f mm\n", stC.dE0M * 1e3, stC.dG, stC.vEpsM[0] * 1e3, stC.vEpsM[1] * 1e3, stC.dEpsV, stC.dAMax,
		       stC.dEpsCalM * 1e3, stC.dDeltaM * 1e3);
	return TRUE;
}

// The camera of the simulation (cfg SIM_CAM=1; sim/SimCamera.h) in place of
// the bridge, before the tasks. SAFETY: its goals are made up, so only the
// simulation (-s) may have it. FALSE: refused, or a setting cannot be used.
BOOL
CRobotIndy7::InitSimCamera()
{
	const ST_CONFIG_SYSTEM& stSys = m_pConfig->System();
	if (stSys.nSimCam == 0)
		return TRUE;
	if (!stSys.bSim || m_bHybridBus)
	{
		DBG_LOG_ERROR("(CRobotIndy7) SIM_CAM=1 is refused outside the simulation (-s)");
		return FALSE;
	}
	if (!m_cTraj.IsInit() || stSys.nSimCamFormat < 0)
	{
		DBG_LOG_ERROR("(CRobotIndy7) SIM_CAM=1 needs the high-level controller, and SIM_CAM_FORMAT tag or base");
		return FALSE;
	}
	const bool bMailbox = obs_method::UsesMailbox(m_nMethod);
	CSimCamera::Config stC{};		// the places past nPlaces are copied too
	stC.dHz = stSys.dSimCamHz;
	stC.dLatencyS = stSys.dSimCamLatencyS;
	stC.dNoiseM = stSys.dSimCamNoiseM;
	stC.bTagFormat = (stSys.nSimCamFormat == 0);
	const std::vector<double>& vObj = stSys.vSimCamObject;
	if (vObj.empty() || vObj.size() % 3 != 0 || vObj.size() / 3 > (size_t)CSimCamera::PLACES)
	{
		DBG_LOG_ERROR("(CRobotIndy7) SIM_CAM_OBJECT_M: three numbers a place, 1 to %d places (%zu numbers)",
		              (int)CSimCamera::PLACES, vObj.size());
		return FALSE;
	}
	stC.nPlaces = (int)(vObj.size() / 3);
	for (int p = 0; p < stC.nPlaces; p++)
		for (int k = 0; k < 3; k++)
			stC.aadObject[p][k] = vObj[3 * p + k];
	for (int k = 0; k < 3; k++)
	{
		stC.adBias[k] = stSys.vSimCamBias[k];
		stC.adTagOffset[k] = m_pConfig->Contract().vTagOffset[k];
	}
	stC.nStateAge = (int)stSys.nSimStateDelay;
	stC.tPeriod = (RTTIME)m_pConfig->Tasks()[0].nPeriod;
	stC.stFilter = AppFilter();
	m_pSimCam = new CSimCamera();
	if (FALSE == m_pSimCam->Start(stC, stSys.strURDFPath.c_str(), m_cTraj.HighLevel().GetParams(), &m_stateSlot,
	                              bMailbox ? &m_obsWriter : NULL, &m_appGoalSlot))
	{
		delete m_pSimCam;
		m_pSimCam = NULL;
		return FALSE;
	}
	if (stSys.nAppBridge != 0)
		printf("[APP] the camera of the simulation is the source of the application: the bridge is not started\n");
	return TRUE;
}

// the bridge of the camera application (paper, Sec. V-C; ROS2PickBridge.h):
// with APP_BRIDGE=1 in the cfg and a build with ROS 2, before the tasks
// start. Also in simulation (-s): the goals from the camera then move the
// simulated arm.
void
CRobotIndy7::InitBridge()
{
	const ST_CONFIG_SYSTEM& stSys = m_pConfig->System();
	m_dAppHover = stSys.dAppHover;
	for (int k = 0; k < 2; k++)
		m_adAppHoverXY[k] = stSys.adAppHoverXY[k];
	m_dAppT = stSys.dAppDurationS;
	if (stSys.nAppBridge == 0 || m_pSimCam != NULL)		// the camera of the simulation is the only source then
		return;
	CROS2PickBridge::Config stCfg;
	stCfg.stFilter = AppFilter();
	stCfg.dLossS = stSys.dAppLossS;
	stCfg.pObs = obs_method::UsesMailbox(m_nMethod) ? &m_obsWriter : NULL;      // InitObs()
	stCfg.pStatus = obs_method::UsesMailbox(m_nMethod) ? &m_obsStatus : NULL;
	stCfg.bTagFormat = stCfg.pObs != NULL && stSys.nAppResultFormat == 1;
	if (stSys.nAppResultFormat < 0)
	{
		printf("[APP] APP_RESULT_FORMAT is neither base nor tag - no bridge\n");
		return;
	}
	if (!stSys.bAppHoverXYOk)
	{
		printf("[APP] APP_HOVER_XY_M is not x y within %.2f m - no bridge\n", CGoalFilter::HOVER_XY_MAX);
		return;
	}
	m_pBridge = new CROS2PickBridge();
	if (FALSE == m_pBridge->Init(stCfg, &m_appGoalSlot))
	{
		delete m_pBridge;
		m_pBridge = NULL;
		printf("[APP] no bridge - the camera application ('p', 'y' 8) is unavailable\n");
	}
}

// JOINT TEST: copy the parameters from the cfg and start the writer of the
// logs (not real-time, before the tasks use them)
void
CRobotIndy7::InitJointTest()
{
	const ST_CONFIG_SYSTEM& stSys = m_pConfig->System();
	const int nJ = CControllerFullDynamicsRT::JT_MAX_DOF;
	for (int i = 0; i < nJ; i++)
	{
		m_adJtDq[0][i] = i < (int)stSys.vJtFastDq.size() ? stSys.vJtFastDq[i] : 0.0;
		m_adJtDq[1][i] = i < (int)stSys.vJtSlowDq.size() ? stSys.vJtSlowDq[i] : 0.0;
	}
	m_adJtT[0] = stSys.dJtFastT;
	m_adJtT[1] = stSys.dJtSlowT;
	m_dJtDwell = stSys.dJtDwell;

	CJointTestLog::Meta& stM = m_stJtMeta;
	memset(&stM, 0, sizeof(stM));
	stM.nDof = (int)stSys.nRobotAxis < nJ ? (int)stSys.nRobotAxis : nJ;
	stM.dDwell = m_dJtDwell;
	stM.dPeriod = (double)m_pConfig->Tasks()[0].nPeriod * 1e-9;
	stM.bSim = stSys.bSim;
	stM.bSimFriction = stSys.bSimFriction;
	stM.nSimStateDelay = stSys.nSimStateDelay;
	stM.nSimTorqueDelay = stSys.nSimTorqueDelay;
	for (int i = 0; i < stM.nDof; i++)
		stM.adSimTauS[i] = (stSys.bSim && i < (int)stSys.vSimTauS.size()) ? stSys.vSimTauS[i] : 0.0;

	if (m_cJtLog.Start(stSys.strJtLogDir.c_str(), "jt-log"))
		DBG_LOG_INFO("(CRobotIndy7) test logs in %s", m_cJtLog.GetDir().c_str());
}

// start the JOINT TEST of menu entry anSel (Dynamics task, DoInput); the
// servo state and the fault counts come from the State slot of the period
BOOL
CRobotIndy7::StartJointTestMenu(int anSel, const task_slots::ST_STATE_SLOT& astState)
{
	typedef CControllerFullDynamicsRT C;
	static const struct { int nTest; C::eJointTestLaw eLaw; const char* pcLaw; const char* pcName; }
		s_astMenu[JT_MENU] = {
			{ 0, C::eJtPDG,   "pdg",   "fast, PD + g"   },
			{ 0, C::eJtCTC,   "ctc",   "fast, CTC"      },
			{ 1, C::eJtCTC,   "ctc",   "slow, CTC"      },
			{ 1, C::eJtCTCFF, "ctcff", "slow, CTC + FF" },
			{ 2, C::eJtStep,  "step",  "torque step (delay test)" },
			{ 3, C::eJtRamp,  "ramp",  "breakaway (tau_s, sign test)" },
			{ 4, C::eJtCTCFF, "ctcff", "sine (rotor inertia)" } };
	if (anSel < 0 || anSel >= JT_MENU)
		return FALSE;
	if (m_pController == NULL || !m_bRTControllerEnabled || !m_pController->IsEnabled())
	{
		printf("[JT] refused - controller not enabled ('r', then 'g')\n");
		return FALSE;
	}
	if (!astState.bServoOn)
	{
		printf("[JT] refused - servo OFF ('h' first)\n");
		return FALSE;
	}
	if (!m_cJtLog.IsIdle())
	{
		printf("[JT] refused - the log of the last test is still being written\n");
		return FALSE;
	}
	const int nT = s_astMenu[anSel].nTest;
	const bool bStep = (s_astMenu[anSel].eLaw == C::eJtStep);
	const bool bRamp = (s_astMenu[anSel].eLaw == C::eJtRamp);
	const bool bSine = (nT == 4);
	const ST_CONFIG_SYSTEM& stSys = m_pConfig->System();
	char acWhy[192];
	const BOOL bOk = bSine ?
		m_pController->StartSineTest(stSys.nSineJoint - 1, stSys.dSineAmp, stSys.dSineFreq, stSys.nSinePeriods,
		                             stSys.dSineV0, stSys.nSineFf ? C::eJtCTCFF : C::eJtCTC, acWhy, sizeof(acWhy)) :
		bStep ?
		m_pController->StartTorqueStep(stSys.nTsJoint - 1, stSys.dTsTau, stSys.dTsOn, stSys.dTsOff, stSys.nTsRep,
		                               acWhy, sizeof(acWhy)) :
		bRamp ?
		m_pController->StartBreakaway(stSys.nBaJoint - 1, stSys.dBaRate, stSys.dBaMax, stSys.dBaQd, stSys.nBaRep,
		                              acWhy, sizeof(acWhy)) :
		m_pController->StartJointTest(m_adJtDq[nT], m_adJtT[nT], m_dJtDwell, s_astMenu[anSel].eLaw,
		                              acWhy, sizeof(acWhy));
	if (FALSE == bOk)
	{
		printf("[JT] refused - %s\n", acWhy);
		return FALSE;
	}
	// what the log needs: the fixed part from Init, the rest as it is now
	CJointTestLog::Meta stM = m_stJtMeta;
	snprintf(stM.acTest, sizeof(stM.acTest), "%s",
	         bSine ? "sine" : bStep ? "step" : bRamp ? "brk" : (nT == 0 ? "fast" : "slow"));
	snprintf(stM.acLaw, sizeof(stM.acLaw), "%s", (bSine && !stSys.nSineFf) ? "ctc" : s_astMenu[anSel].pcLaw);
	stM.nRun = ++m_anJtRuns[anSel];
	stM.dT = (bStep || bRamp || bSine) ? 0.0 : m_adJtT[nT];
	stM.nSineJoint = bSine ? stSys.nSineJoint : 0;
	stM.dSineAmp = bSine ? stSys.dSineAmp : 0.0;
	stM.dSineFreq = bSine ? stSys.dSineFreq : 0.0;
	stM.nSinePeriods = bSine ? stSys.nSinePeriods : 0;
	stM.dSineV0 = bSine ? stSys.dSineV0 : 0.0;
	stM.nBaJoint = bRamp ? stSys.nBaJoint : 0;
	stM.dBaRate = bRamp ? stSys.dBaRate : 0.0;
	stM.dBaMax = bRamp ? stSys.dBaMax : 0.0;
	stM.dBaQd = bRamp ? stSys.dBaQd : 0.0;
	stM.nBaRep = bRamp ? stSys.nBaRep : 0;
	stM.bFfGate = m_pController->GetFrictionFFGate() ? TRUE : FALSE;
	stM.nStepJoint = bStep ? stSys.nTsJoint : 0;
	stM.dStepTau = bStep ? stSys.dTsTau : 0.0;
	stM.dStepOn = bStep ? stSys.dTsOn : 0.0;
	stM.dStepOff = bStep ? stSys.dTsOff : 0.0;
	stM.nStepRep = bStep ? stSys.nTsRep : 0;
	for (int i = 0; i < stM.nDof; i++)
	{
		stM.adDq[i] = (bStep || bRamp || bSine) ? 0.0 : m_adJtDq[nT][i];
		stM.adB[i] = m_pController->GetRotorInertiaAxis((UINT)i);
		m_pController->GetControlGain((UINT)i, &stM.adKp[i], &stM.adKd[i]);
		stM.adKf[i] = (s_astMenu[anSel].eLaw == C::eJtCTCFF && !(bSine && !stSys.nSineFf)) ?
		              m_pController->GetFrictionFFAxis((UINT)i) : 0.0;
		stM.adTauMax[i] = m_pController->GetTorqueLimit((UINT)i);
	}
	m_stJtRt0 = astState.stFaults;
	m_nJtCtrlFaults0 = m_nCtrlFaults.load(std::memory_order_relaxed);   // the Dynamics task: its own count
	m_nJtDropouts0 = m_nDriveDropouts.load(std::memory_order_acquire);  // the EtherCAT task's count
	m_uJtAllocs0 = m_uAllocUpdate;
	m_cJtLog.Open(stM);
	if (bRamp)
		printf("[JT] start: %s, run %d, J%d, ramp %.2f N m/s up to %.1f N m, moved above %.3f rad/s or %.0f mrad, "
		       "%d ramps each way%s - 'x' stops\n", s_astMenu[anSel].pcName, stM.nRun, stSys.nBaJoint, stSys.dBaRate,
		       stSys.dBaMax, stSys.dBaQd, 1e3 * CControllerFullDynamicsRT::BA_MOVE_RAD, stSys.nBaRep,
		       m_cJtLog.IsStarted() ? "" : " (not logged)");
	else if (bSine)
	{
		// the reach of the sweep: v0 (Tf/2 + Tc + 2 Tf/pi) + A, Tf two periods, Tc (N - 8)/2 periods
		const double dTf = 2.0 / stSys.dSineFreq, dTc = (stSys.nSinePeriods - 8) / (2.0 * stSys.dSineFreq);
		const double dReach = stSys.dSineAmp + (stSys.dSineV0 > 0.0 ? stSys.dSineV0 * (dTf / 2.0 + dTc + 2.0 * dTf / M_PI)
		                                                             : 0.0);
		printf("[JT] start: %s, run %d, J%d, %.3f rad at %.2f Hz on a sweep of +-%.2f rad/s, %d periods "
		       "(sine peak %.2f rad/s, %.1f rad/s^2; reach %.3f rad from q0)%s - 'x' stops\n", s_astMenu[anSel].pcName,
		       stM.nRun, stSys.nSineJoint, stSys.dSineAmp, stSys.dSineFreq, stSys.dSineV0,
		       stSys.nSinePeriods, stSys.dSineAmp * 2.0 * M_PI * stSys.dSineFreq,
		       stSys.dSineAmp * 4.0 * M_PI * M_PI * stSys.dSineFreq * stSys.dSineFreq, dReach,
		       m_cJtLog.IsStarted() ? "" : " (not logged)");
	}
	else if (bStep)
		printf("[JT] start: %s, run %d, J%d, step %.2f N m, on %.2f s, off %.2f s, %d steps%s - 'x' stops\n",
		       s_astMenu[anSel].pcName, stM.nRun, stSys.nTsJoint, stSys.dTsTau, stSys.dTsOn, stSys.dTsOff,
		       stSys.nTsRep, m_cJtLog.IsStarted() ? "" : " (not logged)");
	else
		printf("[JT] start: %s, run %d, T %.1f s, dwell %.1f s%s - 'x' stops\n", s_astMenu[anSel].pcName,
		       stM.nRun, stM.dT, m_dJtDwell, m_cJtLog.IsStarted() ? "" : " (not logged)");
	return TRUE;
}

void
CRobotIndy7::StopServices()
{
	// the bridge after the real-time tasks, the only callers of its RT methods
	if (m_pBridge != NULL)
	{
		m_pBridge->DeInit();
		delete m_pBridge;
		m_pBridge = NULL;
	}
	if (m_pSimCam != NULL)
	{
		m_pSimCam->Stop();
		delete m_pSimCam;
		m_pSimCam = NULL;
	}
	m_cView.Stop();
	m_cJtLog.Stop();
	m_cHlLog.Stop();
	m_cObsLog.Stop();
	m_cTimingLog.Stop();      // after the EtherCAT task has ended
}

// -t DIR: the header of the timing log (key=value lines, read by
// tools/timing_summary.py), then the writer. Before the tasks.
void
CRobotIndy7::StartTimingLog()
{
	const VEC_TASK_CONF& vTasks = m_pConfig->Tasks();
	const BOOL bSim = m_pConfig->System().bSim;
	const INT32 nPeriod = vTasks[0].nPeriod;
	char acHost[64] = "";
	gethostname(acHost, sizeof(acHost) - 1);
	struct utsname stU;
	memset(&stU, 0, sizeof(stU));
	uname(&stU);
	char acCmd[640] = "";
	FILE* fp = fopen("/proc/cmdline", "r");
	if (fp != NULL)
	{
		if (fgets(acCmd, sizeof(acCmd), fp) == NULL)
			acCmd[0] = '\0';
		fclose(fp);
		acCmd[strcspn(acCmd, "\n")] = '\0';
	}
	char acStamp[32];
	const time_t tNow = time(NULL);
	struct tm stTm;
	localtime_r(&tNow, &stTm);
	strftime(acStamp, sizeof(acStamp), "%Y-%m-%d %H:%M:%S %Z", &stTm);

	char acLine[768];
	TSTRING strHead = "format=g2t-timing-1\nrecord_bytes=60\n"
	                  "fields=period,w_ns,s_ns,e_ns,dyn_ns,hl_ns,sim_ns,sync_ns,flags,flags2,recv_ns,send_ns,"
	                  "traj_w_ns,traj_e_ns,dyn_w_ns,dyn_e_ns\n"
	                  "flag_bits=OP:1,WKC:2,LATE:4,MISSED:8,OVERRUN:16,LAW:32,HL:64,TRACK:128,STOP:256,"
	                  "SIM:512,BUS:1024,SERVO:2048,BUSSERVO:4096,TEST:8192,R5:16384,NOSTATE:32768\n"
	                  "flag2_bits=TORQUE_LATE:1\n";
	snprintf(acLine, sizeof(acLine), "mode=%s\nperiod_ns=%d\ndeadline_ns=%llu\ncpu=%d\npriority=%d\n",
	         m_bHybridBus ? "hybrid" : (bSim ? "simulation" : "robot"), (int)nPeriod,
	         (unsigned long long)(m_stRt.tDeadline > 0 ? m_stRt.tDeadline : (RTTIME)nPeriod),
	         (int)vTasks[0].nCpu, (int)vTasks[0].nPriority);
	strHead += acLine;
	// where the EtherCAT task runs; S1, S2: how long after the release of the R5's period the tasks here are
	// released (each has its own: InitR5Link)
	snprintf(acLine, sizeof(acLine), "arch=%s\n", arch::Name(m_nArch));
	strHead += acLine;
	if (m_pLink != NULL)
	{
		snprintf(acLine, sizeof(acLine), "wake_delay_ns=%d\n", (int)(m_nArch == arch::eS2 ?
		         m_pConfig->R5Link().nWakeDelayS2Ns : m_pConfig->R5Link().nWakeDelayNs));
		strHead += acLine;
	}
	// the tasks of the pipeline: name:priority:cpu of every periodic task, in the order of the cfg
	strHead += "tasks=";
	for (size_t n = 0, nAdded = 0; n < vTasks.size(); n++)
	{
		if (vTasks[n].nPeriod == 0 || !vTasks[n].bEnabled)
			continue;
		TSTRING strName = vTasks[n].strName;
		for (size_t k = 0; k < strName.size(); k++)
			if (strName[k] == ' ' || strName[k] == ',' || strName[k] == ':' || strName[k] == '\n')
				strName[k] = '_';
		snprintf(acLine, sizeof(acLine), "%s%s:%d:%d", nAdded ? "," : "", strName.c_str(),
		         (int)vTasks[n].nPriority, (int)vTasks[n].nCpu);
		strHead += acLine;
		nAdded++;
	}
	// their START_DELAY, same order: t_w of a task counts from its own release
	strHead += "\nstart_delay_ns=";
	for (size_t n = 0, nAdded = 0; n < vTasks.size(); n++)
	{
		if (vTasks[n].nPeriod == 0 || !vTasks[n].bEnabled)
			continue;
		snprintf(acLine, sizeof(acLine), "%s%d", nAdded++ ? "," : "", (int)vTasks[n].nStartDelay);
		strHead += acLine;
	}
	strHead += "\n";
	if (m_pcEcatMaster != NULL)
	{
		const ST_CONFIG_ECAT_MASTER& stM = m_pConfig->Master();
		snprintf(acLine, sizeof(acLine), "bus_slaves=%u\nsync_mode=%s\nsync0_shift_ns=%d\n",
		         m_pcEcatMaster->GetSlaveCnt(), CConfig::SyncModeName(stM.nSyncMode),
		         stM.nSyncMode == eSyncDc ? (int)stM.nDcSync0Shift : 0);
		strHead += acLine;
		// the file the slaves of the bus came from: the cfg, or -B FILE (another bus, e.g. the L7N bench)
		strHead += "bus_cfg=" + (m_pConfig->BusPath().empty() ? m_pConfig->Path() : m_pConfig->BusPath()) + "\n";
	}
	snprintf(acLine, sizeof(acLine), "cfg=%s\nhost=%s\nkernel=%s\ncreated=%s\ncmdline=%s\ncall_timing=%d\n",
	         m_pConfig->Path().c_str(), acHost, stU.release, acStamp, acCmd, call_timing::g_bOn ? 1 : 0);
	strHead += acLine;
	m_cTimingLog.Start(m_strTimingDir.c_str(), strHead);
}

BOOL
CRobotIndy7::IsAnyBusServoOn() const
{
	for (size_t i = 0; i < m_vDrives.size(); i++)
		if (m_vDrives[i]->IsServoOn())
			return TRUE;
	return FALSE;
}

// the drives, on the command word of the Dynamics task (DoInput: 'h', 'j',
// 'e', 'x'); EtherCAT task, before the send. The interlocks of the commands
// (controller enabled, gravity compensation) were checked where the key was
// read. With -b the drives of the bus are not joints of the arm: they stay off.
void
CRobotIndy7::ApplyServoCommand(int anCmd)
{
	switch (anCmd)
	{
		case task_slots::eServoCmdOn:
			for (CJoint* p : m_vJoints)
				p->ServoOn();
			break;
		case task_slots::eServoCmdOff:
			for (CJoint* p : m_vJoints)
				p->ServoOff();
			break;
		case task_slots::eServoCmdStop:
			for (CJoint* p : m_vJoints)
				p->StopAxis();
			break;
		default:
			break;
	}
}

// a drive dropout (EtherCAT task, before the send; see Indy7Ctrl.h): every
// joint servo off, which also clears the on-request of a drive that is
// already off, so that none enables itself again when the E-stop is
// released; then the counts, and the stop of the motion, which the Dynamics
// task makes in this period. One message per dropout: the detection rests
// until the next 'h'.
void
CRobotIndy7::DriveDropout(uint32_t auLost, uint32_t auPeriod)
{
	for (CJoint* p : m_vJoints)
		p->ServoOff();
	if (m_nDriveDropouts.load(std::memory_order_relaxed) == 0)
		m_uDropoutFirst = auPeriod;
	m_uDropoutLast = auPeriod;
	m_nDriveDropouts.fetch_add(1, std::memory_order_acq_rel);
	m_nDriveStop.store(1, std::memory_order_release);
	char acJ[64] = "";
	int nLen = 0;
	for (int i = 0; i < GetTotalAxis() && i < 32 && nLen < (int)sizeof(acJ) - 8; i++)
		if (auLost & (1u << i))
			nLen += snprintf(acJ + nLen, sizeof(acJ) - (size_t)nLen, "%sJ%d", nLen > 0 ? " " : "", i + 1);
	DBG_LOG_ERROR(">>> DRIVE DROPOUT (period %u): %s left Operation enabled during servo on (E-stop, or a fault "
	              "of the drive) - SERVO OFF (all joints, brakes), motion stopped; no drive enables by itself: "
	              "clear the cause (release the E-stop), then 'h'", (unsigned)auPeriod, acJ);
	if (m_pLink != NULL)
	{
		// --arch S1 has one more cause: the R5 switches the servo off when the torque of the application stops coming
		const ipc_state_t& stR5 = m_pLink->State();
		printf("[R5] in that period the R5 had the torque of period %u, %u before it (1: in time; from the "
		       "TORQUE_STALE_LIMIT of the firmware on, the R5 itself switched the servo off)\n",
		       (unsigned)stR5.torque_period, (unsigned)(stR5.period - stR5.torque_period));
	}
}

// a servo on that has not brought every joint to Operation enabled within
// SERVO_ON_TIMEOUT_MS (EtherCAT task, before the send): withdrawn as a
// dropout is, so that it cannot wait for the E-stop to be released and
// enable the drives then. The joints that are missing, with their 0x6041
// (Switch on disabled ..40/..50, Ready ..21/..31, Fault ..08/..18).
void
CRobotIndy7::ServoOnExpired(uint32_t auMissing, const uint16_t* apusStatus, uint32_t auPeriod)
{
	for (CJoint* p : m_vJoints)
		p->ServoOff();
	m_nServoExpired++;
	m_nDriveStop.store(1, std::memory_order_release);
	char acJ[160] = "";
	int nLen = 0;
	for (int i = 0; i < GetTotalAxis() && i < 32 && nLen < (int)sizeof(acJ) - 24; i++)
		if (auMissing & (1u << i))
			nLen += snprintf(acJ + nLen, sizeof(acJ) - (size_t)nLen, "%sJ%d (0x%04x)", nLen > 0 ? " " : "", i + 1,
			                 (unsigned)apusStatus[i]);
	DBG_LOG_ERROR(">>> SERVO ON NOT COMPLETE after %d ms (period %u): %s not in Operation enabled - the request "
	              "is withdrawn, SERVO OFF (all joints); clear the cause (E-stop, a fault of the drive), then 'h'",
	              m_nServoOnTimeoutMs, (unsigned)auPeriod, acJ);
}

// the timing of the tasks, printed when they have ended
void
CRobotIndy7::PrintRtSummary() const
{
	const RtStats& st = m_stRt;
	const double dN = st.nCycles > 0 ? (double)st.nCycles : 1.0;
	if (m_pLink == NULL)
	{
		printf("[RT] EtherCAT task: %ld cycles of %.3f ms: t_w (release to start) mean %.1f us, max %.1f us; "
		       "t_s (start to send) mean %.1f us, max %.1f us; t_e (start to end) mean %.1f us, max %.1f us\n",
		       st.nCycles, (double)st.tPeriod * 1e-6, st.dWSum / dN * 1e-3, (double)st.tWMax * 1e-3,
		       st.dSSum / dN * 1e-3, (double)st.tSMax * 1e-3, st.dESum / dN * 1e-3, (double)st.tEMax * 1e-3);
		printf("[RT] EtherCAT task faults: %ld late releases (more than a period late), %ld overruns, %ld missed "
		       "send deadlines (t_w + t_s > %.0f us)\n", st.nLate, st.nOverruns, st.nMissed,
		       (double)st.tDeadline * 1e-3);
	}
	else
	{
		// --arch S1, S2: the exchange, its send and its faults are those of the R5 (the lines of the link below)
		printf("[RT] EtherCAT task (--arch %s: here it takes the State slot of the R5): %ld cycles of %.3f ms: t_w "
		       "(release to start) mean %.1f us, max %.1f us; t_e (start to end) mean %.1f us, max %.1f us; %ld late "
		       "releases (more than a period late), %ld overruns\n", arch::Name(m_nArch), st.nCycles,
		       (double)st.tPeriod * 1e-6, st.dWSum / dN * 1e-3, (double)st.tWMax * 1e-3, st.dESum / dN * 1e-3,
		       (double)st.tEMax * 1e-3, st.nLate, st.nOverruns);
		m_pLink->PrintSummary();
		if (m_pShadow != NULL)
			m_pShadow->PrintSummary();
	}
	// --arch S2: the control task of the R5, as its reports tell it
	if (m_pS2 != NULL)
	{
		const CControlClient::Counts& c = m_pS2->GetCounts();
		const ipc_report_t& r = m_pS2->Report();
		printf("[S2] reports of the R5's control task: %ld taken, %ld of a period with a state of the arm; %ld of such "
		       "a period not taken (the tasks here came late: periods that the logs miss)\n", c.nReports,
		       c.nStateReports, c.nStateMissed);
		printf("[S2] commands: %ld written, %ld refused by the R5, %ld written again after a refusal for a period "
		       "without a state, %ld dropped here (it did not answer); goals written: %ld, taken by the R5 in this run: "
		       "%ld\n", c.nCommands, c.nRefused, c.nSentAgain, c.nQueueFull, c.nGoals, c.nGoalsTaken);
		if (m_pObsRingR5 != NULL)		// the goals of the application are the receiver's there
			printf("[S2] the receiver of the camera results on the R5 (since it started): %u results taken, %u object "
			       "positions written (the goals of a run of the application); %u of its log entries were "
			       "overwritten before they were taken here\n",
			       (unsigned)m_stObsR5Counts.taken, (unsigned)m_stObsR5Counts.goals, (unsigned)m_stObsRing.lost);
		printf("[S2] time on the R5, in the reports taken: high-level controller mean %.1f us, max %.1f us (%ld "
		       "periods); control law mean %.1f us, max %.1f us (%ld periods)\n",
		       c.nTraj > 0 ? c.dTrajNsSum / (double)c.nTraj * 1e-3 : 0.0, (double)c.uTrajNsMax * 1e-3, c.nTraj,
		       c.nLaw > 0 ? c.dLawNsSum / (double)c.nLaw * 1e-3 : 0.0, (double)c.uLawNsMax * 1e-3, c.nLaw);
		if (m_pS2->HasReport())
		{
			// the R5 counts from its own start: of this run is what came after the first report taken
			printf("[S2] the R5 in this run: %ld periods without a state of the arm; its planner: %ld plans, the "
			       "longest %u us; %ld IK, the longest %u us; %ld plans not back in their period\n", c.nNoState,
			       c.nPlans, (unsigned)c.uPlanUsMax, c.nIks, (unsigned)c.uIkUsMax, c.nPlanLate);
			printf("[S2] the R5 as this run leaves it (its period %u): controller %s, %s, %s\n", (unsigned)r.in.period,
			       (r.state & IPC_CTL_ENABLED) ? "on" : "off",
			       (r.state & IPC_CTL_SERVO_ASKED) ? "the servo asked on" : "the servo not asked",
			       r.traj_state == (uint32_t)CTrajectoryRT::eRunning ? "a motion runs there" : "no motion");
		}
	}
	// ... and its control a second time, here (--shadow)
	if (m_pFollow != NULL)
	{
		const CControlFollower::Counts& f = m_pFollow->GetCounts();
		printf("[S2] the control of the R5 a second time here: %ld periods with a state; torque of the law in %ld of "
		       "them, %ld differ from the R5's by more than %g N m, largest difference %g N m; reference in %ld, %ld "
		       "differ by more than %g rad, largest difference %g rad; apart in %ld (a report that did not arrive, a "
		       "start before this run, a plan that one planner had late: until the next start; not compared)\n",
		       f.nPeriods, f.nLaw, f.nTauDiff, CControlFollower::TAU_TOL, f.dTauDiffMax, f.nTraj, f.nRefDiff,
		       CControlFollower::REF_TOL, f.dRefDiffMax, f.nApart);
		printf("[S2] time of the two parts here, in the periods compared: high-level controller mean %.1f us, max "
		       "%.1f us; control law mean %.1f us, max %.1f us\n",
		       f.nTraj > 0 ? f.dTrajNsSum / (double)f.nTraj * 1e-3 : 0.0, (double)f.uTrajNsMax * 1e-3,
		       f.nLaw > 0 ? f.dLawNsSum / (double)f.nLaw * 1e-3 : 0.0, (double)f.uLawNsMax * 1e-3);
	}
	// the two parts of the control task (t_w of the dynamics part counts from the release)
	const task_slots::ST_TASK_TIMING* apT[2] = { &m_stTrajTiming, &m_stDynTiming };
	const char* apcName[2] = { "Control task, trajectory part", "Control task, dynamics part" };
	for (int k = 0; k < 2; k++)
	{
		const task_slots::ST_TASK_TIMING& t = *apT[k];
		const double dM = t.nCycles > 0 ? (double)t.nCycles : 1.0;
		printf("[RT] %s: %ld cycles of %.3f ms: t_w mean %.1f us, max %.1f us; t_e mean %.1f us, max %.1f us; "
		       "%ld late releases, %ld overruns\n", apcName[k], t.nCycles, (double)t.tPeriod * 1e-6,
		       t.dWSum / dM * 1e-3, (double)t.tWMax * 1e-3, t.dESum / dM * 1e-3, (double)t.tEMax * 1e-3, t.nLate,
		       t.nOverruns);
	}
	// the planner task (TaskPlanner.cpp)
	CHlLink::Stats stPl;
	if (m_cTraj.GetPlannerStats(stPl))
		printf("[RT] planner task: %u plans, the longest calculation %.1f us; %u IK, the longest %.1f us from its "
		       "request to its result; %ld plans not back in their period (asked for again)\n", (unsigned)stPl.uPlans,
		       stPl.dPlanMaxUs, (unsigned)stPl.uIks, stPl.dIkMaxUs, m_cTraj.PlansLate());
	else
		printf("[RT] planner task: nothing was asked of it\n");
	printf("[RT] pipeline: %ld periods without a fresh torque while OP (the last target stayed), %ld periods with a "
	       "reference too old to follow, %ld references refused during a JOINT TEST\n",
	       m_nTorqueStale, m_nRefStale, m_nRefRefused);
	if (m_pcEcatMaster != NULL)
	{
		if (m_pcEcatMaster->IsDc())
			printf("[RT] incomplete working counters: %ld; DC: largest system-time difference %u ns (while OP)\n",
			       st.nWkc, st.uSyncDiffMax);
		else
			printf("[RT] incomplete working counters: %ld\n", st.nWkc);
	}
	// the controller faults (TaskDynamics.cpp): latches, and the cycles in
	// which the law failed (zero torque)
	const long nCtrlFaults = m_nCtrlFaults.load(std::memory_order_acquire);
	if (nCtrlFaults > 0 && m_pS2 != NULL)
		printf("[RT] controller faults: %ld of the law on the R5 (first at its period %u, last at its period %u; "
		       "non-finite state or torque: zero torque, the drives off)\n", nCtrlFaults, (unsigned)m_uCtrlFaultFirst,
		       (unsigned)m_uCtrlFaultLast);
	else if (nCtrlFaults > 0)
		printf("[RT] controller faults: %ld (first at period %u, last at period %u); the law failed in %ld cycle%s "
		       "(non-finite state or torque: zero torque, the drives off)\n", nCtrlFaults,
		       (unsigned)m_uCtrlFaultFirst, (unsigned)m_uCtrlFaultLast, m_nCtrlFaultCycles,
		       m_nCtrlFaultCycles == 1 ? "" : "s");
	else
		printf("[RT] controller faults: 0\n");
	// the drive dropouts and the servo ons (TaskEtherCAT.cpp)
	const long nDropouts = m_nDriveDropouts.load(std::memory_order_acquire);
	if (nDropouts > 0)
		printf("[RT] drive dropouts: %ld (first at period %u, last at period %u): a drive left Operation enabled "
		       "during servo on, every joint went off\n", nDropouts, (unsigned)m_uDropoutFirst,
		       (unsigned)m_uDropoutLast);
	else
		printf("[RT] drive dropouts: 0\n");
	printf("[RT] servo on: %ld completed, the longest in %.0f ms ('h' to every joint in Operation enabled); %ld "
	       "refused (a drive in Switch on disabled), %ld withdrawn (not complete after %d ms)\n", m_nServoOnDone,
	       (double)m_tServoOnMax * 1e-6, m_nServoRefused, m_nServoExpired, m_nServoOnTimeoutMs);
	if (malloc_count::Enabled())
		printf("[MALLOC] control law (Update): %lu heap allocations in %lu cycles (at most %lu in one cycle); "
		       "whole cycle of the Dynamics task: %lu; EtherCAT task: %lu; Trajectory task: %lu\n",
		       m_uAllocUpdate, m_uAllocCycles, m_uAllocUpdateMaxCycle, m_uAllocCycle, m_uAllocEcat, m_uAllocTraj);
	// call timing: the table, and with -t the file next to the timing log
	if (call_timing::g_bOn)
	{
		printf("[CALLS] time of the library calls of the control law (G2T_CALL_TIMING):\n");
		call_timing::Print(stdout);
		TSTRING strPath = m_cTimingLog.GetPath();
		const size_t uSlash = strPath.rfind('/');
		const size_t uPos = strPath.find("timing_", uSlash == TSTRING::npos ? 0 : uSlash);
		if (uPos != TSTRING::npos && strPath.size() > 4 && strPath.compare(strPath.size() - 4, 4, ".bin") == 0)
		{
			strPath.replace(strPath.size() - 4, 4, ".txt");
			strPath.replace(uPos, 7, "calls_");
			FILE* fp = fopen(strPath.c_str(), "w");
			if (fp != NULL)
			{
				fprintf(fp, "# call timing of the control law and the high-level controller (CallTiming.h), "
				        "%ld periods of the EtherCAT task\n", st.nCycles);
				call_timing::Print(fp);
				fclose(fp);
				printf("[CALLS] -> %s\n", strPath.c_str());
			}
			// the histograms next to it (calls_<stamp>.hist)
			strPath.replace(strPath.size() - 4, 4, ".hist");
			fp = fopen(strPath.c_str(), "w");
			if (fp != NULL)
			{
				call_timing::PrintHist(fp);
				fclose(fp);
				printf("[CALLS] -> %s\n", strPath.c_str());
			}
		}
	}
}

BOOL
CRobotIndy7::InitController()
{
	const ST_CONFIG_SYSTEM& stSys = m_pConfig->System();
	const unsigned int dof = (unsigned int)stSys.nRobotAxis;
	if (dof == 0)
	{
		DBG_LOG_ERROR("(CRobotIndy7) cannot initialize the controller: ROBOT_DOF = 0");
		return FALSE;
	}
	m_pController = new CControllerFullDynamicsRT(stSys.strURDFPath, dof);
	m_pController->EnableRTMode(TRUE);
	m_pController->SetDeadline(500000);    // 500 us

	// the controller starts in gravity compensation; the motions (JOINT
	// TEST, TRACK, HOME) start from there on a command, when their start
	// conditions hold
	m_pController->SetControlMode(CControllerFullDynamicsRT::eGravityCompensation);
	if (!m_pController->Init())
	{
		DBG_LOG_ERROR("(CRobotIndy7) cannot initialize the controller (URDF %s)", stSys.strURDFPath.c_str());
		delete m_pController;
		m_pController = NULL;
		return FALSE;
	}

	// the gains of eq. (5) (Table 7)
	std::vector<double> Kp(dof), Kd(dof);
	for (unsigned int i = 0; i < dof; i++)
	{
		Kp[i] = stSys.vKp[i];
		Kd[i] = stSys.vKd[i];
	}
	m_pController->SetControlGains(Kp, Kd);

	// the friction feedforward K_f of eq. (7) [N m] (KF_n; 0: off), the rotor
	// inertias B (ROTOR_INERTIA_n [kg m^2], eq. (4)), and the gate of eq. (7)
	{
		std::vector<double> Kf(dof, 0.0);
		for (unsigned int i = 0; i < dof && i < stSys.vKf.size(); i++)
			Kf[i] = stSys.vKf[i];
		m_pController->SetFrictionFF(Kf);
		std::vector<double> vB(dof, 0.0);
		for (unsigned int i = 0; i < dof && i < stSys.vRotorB.size(); i++)
			vB[i] = stSys.vRotorB[i];
		m_pController->SetRotorInertia(vB);
		if (dof == 6)
			printf("[B] rotor inertias [kg m^2]: %.5f %.5f %.5f %.5f %.5f %.5f%s\n", vB[0], vB[1], vB[2], vB[3],
			       vB[4], vB[5], vB[5] > 0.0 ? "" : " (J6: none - J6 cannot follow a reference)");
		m_pController->SetFrictionFFGate(stSys.nFfGate != 0);
		if (stSys.nFfGate == 0)
			printf("[FF] FRICTION_FF_GATE=0: the friction feedforward acts WITHOUT its gate (ablation)\n");
	}

	// the torque limit tau_max per joint: TORQUE_LIMIT_U of the joint drives,
	// in the order of the bus
	{
		std::vector<double> vTauMax;
		const VEC_ECAT_SLAVE_CONF& vSlaves = m_pConfig->Slaves();
		for (size_t i = 0; i < vSlaves.size() && vTauMax.size() < dof; i++)
			if (vSlaves[i].nSlaveType == 0)
				vTauMax.push_back(vSlaves[i].dTorLimitU);
		vTauMax.resize(dof, 0.0);
		m_pController->SetTorqueLimits(vTauMax);
	}

	// the vectors of the Dynamics task
	m_vCurrentPos.resize(dof, 0.0);
	m_vCurrentVel.resize(dof, 0.0);
	m_vCurrentTor.resize(dof, 0.0);
	m_vOutputTorque.resize(dof, 0.0);

	DBG_LOG_INFO("(CRobotIndy7) controller initialized, DOF %u", dof);
	DBG_LOG_INFO("(CRobotIndy7) gains Kp: [%.1f, %.1f, %.1f, %.1f, %.1f, %.1f]", Kp[0], Kp[1], Kp[2], Kp[3], Kp[4],
	             Kp[5]);
	DBG_LOG_INFO("(CRobotIndy7) gains Kd: [%.1f, %.1f, %.1f, %.1f, %.1f, %.1f]", Kd[0], Kd[1], Kd[2], Kd[3], Kd[4],
	             Kd[5]);

	if (TRUE == stSys.bEnableControllerAtStartup)
		EnableController(TRUE);
	return TRUE;
}

// the high-level controller of the Trajectory task (TRACK, HOME; paper,
// Sec. IV-C, Table 9): parameters from the cfg, a model instance of its own,
// and the goal slot that it reads. Its period is that of the Trajectory task
// (TASK1).
BOOL
CRobotIndy7::InitTrajectory()
{
	const ST_CONFIG_SYSTEM& stS = m_pConfig->System();
	const unsigned int dof = (m_pController != NULL) ? m_pController->GetDOF() : 0;
	const double dTs = (double)m_pConfig->Tasks()[1].nPeriod * 1e-9;

	CHighLevelRT::Params stP = CHighLevelRT::DefaultParams();
	stP.dDelta     = stS.dHlDelta;
	stP.dLambda    = stS.dHlLambda;
	stP.dStepMax   = stS.dHlStepMax;
	stP.dTol       = stS.dHlTol;
	stP.nIterMax   = stS.nHlIterGoal;
	stP.nPlanAhead = stS.nHlPlanAhead;
	stP.dVelMax    = stS.dHlVelMax;
	stP.dAccMax    = stS.dHlAccMax;
	stP.dJerkMax   = stS.dHlJerkMax;
	stP.dMargin    = stS.dHlMargin;
	stP.dLead      = stS.dHlLead;
	stP.bStepRef   = (stS.nHlStepBaseline != 0);
	for (int i = 0; i < CHighLevelRT::DOF && i < (int)stS.vHlReadyQ.size(); i++)
		stP.adQr[i] = stS.vHlReadyQ[i];
	if (dof != (unsigned int)CHighLevelRT::DOF || FALSE == m_cTraj.Init(stS.strURDFPath.c_str(), dTs, stP))
		DBG_LOG_WARN("(CRobotIndy7) high-level controller unavailable - TRACK and HOME are refused");
	m_cTraj.SetGoalSlot(&m_goalSlot);
	return TRUE;
}

BOOL
CRobotIndy7::EnableController(BOOL abEnable)
{
	if (m_pController == NULL)
	{
		DBG_LOG_ERROR("(CRobotIndy7) the controller is not initialized");
		return FALSE;
	}
	m_pController->Enable(abEnable);
	m_bRTControllerEnabled = abEnable;
	DBG_LOG_INFO("(CRobotIndy7) controller %s", abEnable ? "ENABLED" : "DISABLED");
	// the controller off ('r') clears a controller fault and ends the fault
	// injection: the operator has acted on it. The drives can then come on
	// again only after 'r' (on) and 'h'; should the law fail in its first
	// cycle, the fault latches again (TaskDynamics.cpp).
	if (!abEnable)
	{
		m_nStateInject = 0;
		m_pController->ClearFaultInjection();
		if (m_bCtrlFault.exchange(false, std::memory_order_acq_rel))
			DBG_LOG_WARN(">>> controller fault cleared (controller off): 'r' switches it on, then 'h'");
	}
	return TRUE;
}

BOOL
CRobotIndy7::SetControllerMode(CControllerFullDynamicsRT::eControlMode aeMode)
{
	if (m_pController == NULL)
	{
		DBG_LOG_ERROR("(CRobotIndy7) the controller is not initialized");
		return FALSE;
	}
	m_pController->SetControlMode(aeMode);
	const char* mode_names[] = {"Gravity Compensation", "JOINT TEST", "TRACK", "HOME"};
	if (aeMode < 4)
		DBG_LOG_INFO("(CRobotIndy7) mode: %s", mode_names[aeMode]);
	return TRUE;
}

// the bus of the robot: the joint drives and the end tool in the order of the
// cfg ([AXIS0]..). With -b the joint drives are not joints of the arm; with
// -B FILE (only with -b) the bus is the list of FILE.
BOOL
CRobotIndy7::InitEtherCAT()
{
	const ST_CONFIG_ECAT_MASTER& stM = m_pConfig->Master();
	const VEC_ECAT_SLAVE_CONF& vSl = m_pConfig->BusSlaves();
	m_pcEcatMaster = new CEcatMaster();
	for (size_t n = 0; n < vSl.size(); n++)
	{
		if (vSl[n].nSlaveType == 0)
		{
			CIndy7Joint* pJ = new CIndy7Joint(vSl[n]);
			m_vDrives.push_back(pJ);
			m_pcEcatMaster->AddSlave(pJ);
		}
		else
		{
			m_pEndTool = new CIndy7EndTool(vSl[n]);
			m_pcEcatMaster->AddSlave(m_pEndTool);
		}
	}
	if (FALSE == m_pcEcatMaster->Init((UINT32)stM.nCycleTime, stM.nSyncMode, stM.nDcSync0Shift))
	{
		DBG_LOG_ERROR("(CRobotIndy7) cannot initialize the EtherCAT master");
		return FALSE;
	}
	if (!m_bHybridBus)
		for (CIndy7Joint* p : m_vDrives)
			m_vJoints.push_back(p);
	else
		DBG_LOG_INFO("(CRobotIndy7) -b: %u joint drives and %s of %s; the drives stay off: OP, power stage "
		             "off, brakes engaged", (unsigned)m_vDrives.size(), m_pEndTool ? "the end tool" : "no end tool",
		             m_pConfig->BusPath().empty() ? "the robot" : m_pConfig->BusPath().c_str());
	return TRUE;
}

// the simulation in place of the bus (paper, Sec. IV and V): the same
// joints, simulated (CSimJoint), and CSimArm (MuJoCo) in place of the bus;
// with -b also the bus of the robot (InitEtherCAT)
BOOL
CRobotIndy7::InitSimulation()
{
	const ST_CONFIG_SYSTEM& stSys = m_pConfig->System();
	const VEC_ECAT_SLAVE_CONF& vSl = m_pConfig->Slaves();
	for (size_t n = 0; n < vSl.size(); n++)
		if (vSl[n].nSlaveType == 0)
		{
			CSimJoint* p = new CSimJoint(vSl[n].strName, vSl[n].nDriveMode);
			m_vSimJoints.push_back(p);
			// S1 with -s: these are the drives of the simulated R5, and the joints of the arm are those of
			// its State slot (InitR5Link). S2: the arm stays here, also with -s
			if (m_nArch != arch::eS1 || m_bHybridBus)
				m_vJoints.push_back(p);
		}
	const int nDof = (int)m_vSimJoints.size();
	if (nDof != stSys.nRobotAxis || nDof > CSimArm::MAX_DOF)
	{
		DBG_LOG_ERROR("(CRobotIndy7) %d simulated joints, ROBOT_DOF=%d", nDof, (int)stSys.nRobotAxis);
		return FALSE;
	}
	const double dPeriod = (double)m_pConfig->Tasks()[0].nPeriod * 1e-9;
	m_pSim = new CSimArm();
	if (FALSE == m_pSim->Init(stSys.strSimMJCFPath.c_str(), nDof, stSys.nSimStateDelay, stSys.nSimTorqueDelay,
	                          stSys.vSimInitialQ.data(), stSys.bSimFriction, stSys.vSimTauS.data(), dPeriod))
		return FALSE;
	// the rotor inertias as the armature of the simulated arm
	if ((int)stSys.vSimArmature.size() >= nDof && FALSE == m_pSim->SetArmature(stSys.vSimArmature.data(), nDof))
		return FALSE;

	/* the controller sees the initial posture from its first cycle on */
	double adQ[CSimArm::MAX_DOF], adQd[CSimArm::MAX_DOF], adTau[CSimArm::MAX_DOF];
	m_pSim->GetMeasured(adQ, adQd, adTau);
	for (int i = 0; i < nDof; i++)
		m_vSimJoints[i]->SetSimState(adQ[i], adQd[i], adTau[i]);

	// -b: the bus of the robot beside the simulated arm (S1, S2: the R5 has it)
	if (TRUE == m_bHybridBus && !arch::OnR5(m_nArch) && FALSE == InitEtherCAT())
		return FALSE;
	return TRUE;
}

namespace {
/* a CPU of the process that neither periodic task is pinned to (-1: none): the simulated R5 is another processor */
int CpuBesideTheTasks(const VEC_TASK_CONF& avTasks)
{
	cpu_set_t stCpus;
	CPU_ZERO(&stCpus);
	if (sched_getaffinity(0, sizeof(stCpus), &stCpus) != 0)
		return -1;
	for (int nCpu = 0; nCpu < CPU_SETSIZE; nCpu++)
		if (CPU_ISSET(nCpu, &stCpus) && nCpu != avTasks[0].nCpu && nCpu != avTasks[1].nCpu)
			return nCpu;
	return -1;
}
}

// --arch S1: the exchange with the R5 in place of the EtherCAT master (r5link/R5Link.h). With -s the R5 is
// simulated as well and takes the arm (sim/SimR5.h); with -b the R5 runs its bus, whose drives stay off, beside
// the arm simulated here; otherwise it runs the bus of the robot, and the joints of the arm are its drives.
// --arch S2: the R5 has the control task too. With -s the simulated R5 runs it (sim/SimR5Control.h) and has no
// arm: the arm stays here, as with -b, and the R5 computes its torque from the state that this side sends.
BOOL
CRobotIndy7::InitR5Link()
{
	const VEC_TASK_CONF& vTasks = m_pConfig->Tasks();
	const ST_CONFIG_R5_LINK& stLink = m_pConfig->R5Link();
	const RTTIME tPeriod = (RTTIME)vTasks[0].nPeriod;
	// the bus of the R5: of the configuration, or of -B FILE; its check value is what the firmware must carry
	uint32_t uDrives = 0;
	for (const ST_CONFIG_ECAT_SLAVE& s : m_pConfig->BusSlaves())
		if (s.nSlaveType == 0)
			uDrives++;
	const uint32_t uCfgCrc = FwCfgCrc(m_pConfig->Master(), m_pConfig->BusSlaves());

	// --shadow, and S2: the check value of this controller, of its constants and of the model that the URDF
	// reader built
	const BOOL bS2 = (m_nArch == arch::eS2) ? TRUE : FALSE;
	const BOOL bSimR5 = (m_pConfig->System().bSim && !m_bHybridBus) ? TRUE : FALSE;
	double adNumbers[SHADOW_NUMBERS];
	uint32_t uShadowCheck = 0;
	if (m_bShadow || bS2)
	{
		RigidBodyDynamics::Model cModel;
		model_code::ModelCode stCode;
		const char* const pcURDF = m_pConfig->System().strURDFPath.c_str();
		if (!ShadowNumbers(*m_pConfig, adNumbers) ||
		    !RigidBodyDynamics::Addons::URDFReadFromFile(pcURDF, &cModel, false, false) ||
		    !model_code::ModelCodeOf(cModel, &stCode))
		{
			DBG_LOG_ERROR("%s: the constants and the model of the controller cannot be told (not the arm of %d joints?)",
			              bS2 ? "--arch S2" : "--shadow", IPC_CTRL_DOF);
			return FALSE;
		}
		uShadowCheck = ShadowCheckValue(ShadowNumbersCrc(adNumbers), stCode.uCrc);
	}

	m_pLink = new CR5Link();
	if (bSimR5)
	{
		CSimR5::Spec stSpec;
		stSpec.tPeriod = tPeriod;
		stSpec.uCfgCrc = uCfgCrc;
		stSpec.nStaleLimit = (int)stLink.nSimStaleLimit;
		stSpec.nPriority = (int)vTasks[0].nPriority;
		stSpec.nCpu = CpuBesideTheTasks(vTasks);
		m_pSimR5 = new CSimR5();
		if (m_bShadow && !bS2)
		{
			// the simulated R5 has the controller that the firmware has: built from the same numbers
			m_pSimShadow = new CShadowControl();
			if (FALSE == m_pSimShadow->Init(m_pConfig->System().strURDFPath.c_str(), adNumbers, uShadowCheck))
				return FALSE;
			m_pSimR5->SetShadow(m_pSimShadow);
		}
		if (bS2)
		{
			// the simulated R5 has the control task that the firmware has, built from the same numbers; its bus has
			// the drives of the configuration, which are not the arm for it
			m_pSimControl = new CControlCycle();
			if (FALSE == m_pSimControl->Init(m_pConfig->System().strURDFPath.c_str(), adNumbers, uShadowCheck))
				return FALSE;
			// its receiver of the camera results, as the firmware builds it (control_ctrl_build)
			volatile uint32_t* const pRegion = m_pSimR5->Region();
			double adObs[OBS_NUMBERS];
			ObsNumbers(*m_pConfig, adObs);
			CControlCycle::ObsLink stObs;
			stObs.pBox = (volatile obs_mailbox_t*)(pRegion + OBS_OFF_MAILBOX / 4u);
			stObs.pStatus = (volatile obs_status_region_t*)(pRegion + OBS_OFF_STATUS / 4u);
			stObs.pRing = (volatile obs_ring_t*)(pRegion + OBS_OFF_RING / 4u);
			stObs.dTicksPerS = (double)link_clock::TicksPerSecond();
			stObs.pNumbers = adObs;
			stObs.uNumbersCrc = ObsNumbersCrc(adObs);
			stObs.uContractCrc = ObsContractCrc(m_pConfig->Contract());
			if (FALSE == m_pSimControl->SetObsLink(stObs))
				printf("[SIM R5] the receiver of the camera results cannot use the [CONTRACT] and APP_* values of the "
				       "cfg: the methods other than M1 are refused\n");
			m_pSimR5->SetControl(m_pSimControl);
			stSpec.uDrives = (unsigned)uDrives;
		}
		if (FALSE == m_pSimR5->Start(stSpec, bS2 ? NULL : m_pSim, bS2 ? std::vector<CSimJoint*>() : m_vSimJoints))
			return FALSE;
		m_pLink->UseRegion(m_pSimR5->Region(), "the simulated R5");
	}
	else if (FALSE == m_pLink->OpenDevice())
		return FALSE;
	if (FALSE == m_pLink->Start(uDrives, uCfgCrc, tPeriod, (RTTIME)(bS2 ? stLink.nWakeDelayS2Ns : stLink.nWakeDelayNs)))
		return FALSE;
	if (bS2)
	{
		const double adNone[3] = { 0.0, 0.0, 0.0 };
		m_uS2Check = uShadowCheck;
		m_pS2 = new CControlClient();
		m_pS2->Init(m_pLink, (double)vTasks[1].nPeriod * 1e-9);
		m_pS2->UseGoalSlot(&m_goalSlot, adNone);
		// the method of this run for the receiver of the R5, which keeps the method of a run before (M1: off), with
		// the check value of its numbers here: a firmware built from other ones refuses it
		double adObs[OBS_NUMBERS];
		ObsNumbers(*m_pConfig, adObs);
		m_uS2ObsCheck = ObsNumbersCrc(adObs);
		// [CONTRACT] and the estimate of this configuration go to the R5 first (IPC_CMD_OBS_NUMBERS), so that a
		// firmware built from other values of them takes these; it takes them only with its receiver off (M1)
		ipc_command_t stObsCmd;
		memset(&stObsCmd, 0, sizeof(stObsCmd));
		m_pS2->Queue(IPC_CMD_OBS, (uint32_t)obs_method::eM1, &stObsCmd);
		stObsCmd.check = m_uS2ObsCheck;
		for (int i = 0; i < OBS_SENT; i++)
			ipc_command_set_number(&stObsCmd, i, adObs[OBS_SENT_INDEX[i]]);
		m_pS2->Queue(IPC_CMD_OBS_NUMBERS, 0u, &stObsCmd);
		memset(&stObsCmd, 0, sizeof(stObsCmd));
		stObsCmd.check = m_uS2ObsCheck;
		m_pS2->Queue(IPC_CMD_OBS, (uint32_t)m_nMethod, &stObsCmd);
		printf("[S2] the control task runs on the R5: commands and goals go there, its report comes back; check value "
		       "of the controller of this configuration 0x%08X, of the receiver of the camera results 0x%08X\n",
		       (unsigned)uShadowCheck, (unsigned)m_uS2ObsCheck);
	}
	if (m_bShadow && bS2)
	{
		// the controller of this configuration, to repeat every period that the R5 reports (heap: now)
		m_pFollow = new CControlFollower();
		if (FALSE == m_pFollow->Init(m_pConfig->System().strURDFPath.c_str(), adNumbers, uShadowCheck))
			return FALSE;
		printf("[S2] --shadow: a controller here repeats every period of the R5's control task from its report, and "
		       "its torque and its reference are compared with those of the report\n");
	}
	else if (m_bShadow)
	{
		m_pShadow = new CShadowTask(m_pLink, uShadowCheck);
		printf("[SHADOW] the control task tells the R5 every period; check value of this controller 0x%08X (its "
		       "constants 0x%08X)\n", (unsigned)uShadowCheck, (unsigned)ShadowNumbersCrc(adNumbers));
	}
	// the joints of the arm are the drives on the bus of the R5, unless the arm is simulated here (-b; S2 also -s)
	if (!m_bHybridBus && !(bS2 && bSimR5))
	{
		const VEC_ECAT_SLAVE_CONF& vSl = m_pConfig->Slaves();
		for (size_t n = 0; n < vSl.size(); n++)
			if (vSl[n].nSlaveType == 0)
			{
				CR5Joint* p = new CR5Joint(vSl[n].strName, m_pLink, (unsigned)m_vR5Joints.size());
				m_vR5Joints.push_back(p);
				m_vJoints.push_back(p);
			}
	}
	else if (m_bHybridBus)
		DBG_LOG_INFO("(CRobotIndy7) -b with --arch %s: the R5 runs the bus of %s (%u joint drives); they stay off",
		             arch::Name(m_nArch), m_pConfig->BusPath().empty() ? "the robot" : m_pConfig->BusPath().c_str(),
		             (unsigned)uDrives);
	// the two periodic tasks follow the period of the R5 from their first release on
	CRtTask::FollowGrid();
	return TRUE;
}

// Stop every motion (see Indy7Ctrl.h). Runs in the Dynamics task (DoInput):
// flag stores, one change of mode, which ends a running JOINT TEST, and the
// stop word for the Trajectory task, which ends TRACK or HOME, the running
// high-level test, and an operator motion (TaskTrajectory.cpp, StopHighLevel).
// Until the Trajectory task has acknowledged (eRefNone), the Dynamics task
// ignores the Reference slot: the stop acts in the period of the key.
void
CRobotIndy7::StopMotion()
{
	m_bJtMenu = false;
	m_bHlMenu = false;
	m_nHlCmd.store(task_slots::HL_CMD_STOP, std::memory_order_release);
	m_bRefInhibit = TRUE;
	if (m_pController != NULL)
		SetControllerMode(CControllerFullDynamicsRT::eGravityCompensation);
}

void
CRobotIndy7::PrintHelp() const
{
	printf("[KEYS] r controller on/off   g gravity compensation   h servo on   j servo off\n"
	       "       x stop (hold in gravity compensation)   e e-stop (servo off, brakes)   q quit\n"
	       "       s print the tool pose   w arm/disarm the pose capture of the hand-eye calibration\n"
	       "       k hold in gravity compensation on/off\n"
	       "[TOOLS] m joint move: absolute joint angles [deg]   t task move: tool position x y z [mm]\n"
	       "       p camera application: the objects in view, a digit follows one\n"
	       "       u joint tests and identification (1-7)   y high-level tests (1-8)\n"
	       "       ? this help%s\n", m_nSimFaultJoint >= 0 ? "   n fault injection (simulation)" : "");
}

// the operator commands, in the Dynamics task after its torque is published.
// The controller and the JOINT TEST are its own; the drives go to the
// EtherCAT task (m_nServoCmd), the high-level motions to the Trajectory task
// (m_nHlCmd); the state of the arm comes from its copy of the State slot
// (m_stDynState), that of the Trajectory task from the Reference slot.
void
CRobotIndy7::DoInput()
{
	using namespace task_slots;
	const char cKey = m_cKeyPress.exchange(' ');
	// JOINT TEST: the key after 'u' selects the test; while a test runs, only
	// the stops act ('x' stop, 'g' float, 'e' e-stop, 'j' servo off - each
	// ends the test)
	if (m_bJtMenu && cKey != ' ')
	{
		m_bJtMenu = false;
		if (cKey >= '1' && cKey < '1' + JT_MENU)
			StartJointTestMenu(cKey - '1', m_stDynState);
		else
			printf("[JT] menu closed\n");
		return;
	}
	// the key after 'y' selects a high-level test: the Trajectory task starts
	// it (its start conditions are checked there)
	if (m_bHlMenu && cKey != ' ')
	{
		m_bHlMenu = false;
		if (cKey >= '1' && cKey < '1' + HL_MENU)
			m_nHlCmd.store(cKey - '0', std::memory_order_release);
		else
			printf("[HL] menu closed\n");
		return;
	}
	// a digit for the object menu of the camera application ('p'), also
	// while the application runs
	if (m_pBridge != NULL && cKey != ' ' && m_pBridge->FeedDigit(cKey))
		return;
	const bool bHlTest = (m_stDynRef.bTest != FALSE);
	if (m_pController != NULL && cKey != ' ' && (m_pController->IsJointTestRunning() || bHlTest))
	{
		const bool bAppMenu = (cKey == 'p' || cKey == 'P') && bHlTest && m_stDynRef.nHlTest == HL_APP;
		switch (cKey)
		{
			case 'x': case 'X': case 'g': case 'G': case 'e': case 'E': case 'j': case 'J':
				break;
			case 'n': case 'N':
				// the fault injection acts during a test too (simulation)
				if (m_nSimFaultJoint >= 0)
					break;
				/* fall through */
			default:
				if (bAppMenu)       // the object menu while the application runs
					break;
				printf("[TEST] key '%c' ignored while a motion runs - "
				       "'x' stop, 'g' float, 'e' e-stop, 'j' servo off\n", cKey);
				return;
		}
	}

	switch (cKey)
	{
		// Servo on and off by the operator. Interlock: the drives enable in
		// cyclic torque mode at zero torque, so the controller must already
		// be enabled ('r') and in gravity compensation before the brakes
		// release. The EtherCAT task switches the drives before its next
		// send. A controller fault keeps them off until the controller has
		// been switched off and on ('r', 'r'). After a drive dropout (the
		// E-stop) 'h' enables them again, but not while a drive stays in
		// Switch on disabled: Shutdown is written in every period while a
		// drive is off, which brings a drive with power to Ready to switch
		// on; one that stays below is held off by the E-stop (or another
		// inhibit), and a request now would wait and enable it when the E-stop
		// is released (TaskEtherCAT.cpp). A request that does not complete
		// within SERVO_ON_TIMEOUT_MS is withdrawn there.
		case 'h':
		case 'H':
			if (m_bCtrlFault.load(std::memory_order_acquire))
			{
				printf("[ARM] refused - controller fault latched; press 'r' (off), 'r' (on), then 'h'\n");
				break;
			}
			if (m_stDynState.uNotReady != 0)
			{
				char acJ[160] = "";
				int nLen = 0;
				for (int i = 0; i < m_stDynState.nDof && i < 32 && nLen < (int)sizeof(acJ) - 24; i++)
					if (m_stDynState.uNotReady & (1u << i))
						nLen += snprintf(acJ + nLen, sizeof(acJ) - (size_t)nLen, "%sJ%d (0x%04x)",
						                 nLen > 0 ? " " : "", i + 1, (unsigned)m_stDynState.ausStatus[i]);
				m_nServoRefused++;
				printf("[ARM] refused - %s in Switch on disabled: E-stop pressed (or the drive inhibited)? "
				       "Release it, then 'h'\n", acJ);
				break;
			}
			if (!m_bRTControllerEnabled ||
			    m_pController->GetControlMode() != CControllerFullDynamicsRT::eGravityCompensation)
			{
				printf("[ARM] refused - press 'r' (controller) then 'g' (grav-comp) first\n");
				break;
			}
			// --arch S2: the controller that would hold the arm is the R5's, with the constants of its firmware
			if (m_pS2 != NULL && !m_bS2SameController)
			{
				printf("[ARM] refused - the controller of the R5 is not the one of this configuration (its check "
				       "value 0x%08X, here 0x%08X)\n", (unsigned)m_pS2->Report().ctrl_crc, (unsigned)m_uS2Check);
				break;
			}
			DBG_LOG_WARN(">>> SERVO ON (all joints, CST) - brakes release, grav-comp holds");
			m_nServoCmd.store(eServoCmdOn, std::memory_order_release);
			break;
		case 'j':
		case 'J':
			// a motion does not go on against the brakes
			if (m_pController != NULL &&
			    (m_pController->IsJointTestRunning() || m_stDynRef.eMode != eRefNone || bHlTest))
				StopMotion();
			DBG_LOG_WARN(">>> SERVO OFF (all joints) - brakes engage");
			m_nServoCmd.store(eServoCmdOff, std::memory_order_release);
			break;
		// The stops. A quick stop of the drives alone does not stop this
		// robot: the CiA 402 state machine of the drive re-arms out of QUICK
		// STOP while the controller still commands its motion. Both stops
		// therefore end the motion first (StopMotion); then
		//   'e' latches servo off, which the state machine cannot undo: the
		//       motors de-energize and the brakes engage; re-arm with 'h'.
		//   'x' keeps the servo on and holds in gravity compensation.
		case 'e':
		case 'E':
			DBG_LOG_WARN(">>> E-STOP: motion stopped, SERVO OFF (brakes)");
			StopMotion();
			m_nServoCmd.store(eServoCmdOff, std::memory_order_release);
			break;
		case 'x':
		case 'X':
			DBG_LOG_WARN(">>> STOP: motion stopped - holding in grav-comp");
			StopMotion();
			// controller not running: the stop of the drives is all that is left
			if (!m_bRTControllerEnabled || m_pController == NULL || !m_pController->IsEnabled())
				m_nServoCmd.store(eServoCmdStop, std::memory_order_release);
			break;
		case 'r':
		case 'R':
			DBG_LOG_INFO(">>> controller: %s", m_bRTControllerEnabled ? "DISABLED" : "ENABLED");
			EnableController(!m_bRTControllerEnabled);   // off: clears a controller fault
			if (m_pS2 != NULL)                           // the controller is the R5's
				QueueControl(m_bRTControllerEnabled ? IPC_CMD_CTRL_ON : IPC_CMD_CTRL_OFF);
			break;
		// fault injection (cfg SIM_FAULT_*, simulation only, refused at Init
		// elsewhere): the next cycle of the law, or every one until 'r'
		// switches the controller off, gets a non-finite torque or measured
		// angle on one joint; or, the drive-dropout test, the EtherCAT task
		// takes the joint out of Operation enabled in the next period; or,
		// the E-stop tests, it cuts or restores the power of every drive in
		// the next period
		case 'n':
		case 'N':
			if (m_nSimFaultJoint < 0 || m_pSim == NULL || m_pcEcatMaster != NULL)
			{
				printf("[FAULT] no fault injection (SIM_FAULT_JOINT=0, or not the simulation)\n");
				break;
			}
			if (m_nSimFaultWhat == 3)
			{
				m_bSimEstop = !m_bSimEstop;
				m_nSimEstopCmd.store(m_bSimEstop ? 1 : 2, std::memory_order_release);
				printf("[FAULT] E-stop %s (simulated): %s\n", m_bSimEstop ? "PRESSED" : "RELEASED",
				       m_bSimEstop ? "every drive loses its power ('n' releases it)" :
				                     "the power is back; a drive still requested on would enable by itself");
				break;
			}
			if (m_nSimFaultWhat == 2)
			{
				if (!m_stDynState.bServoOn)
				{
					printf("[FAULT] refused - servo OFF ('h' first): the dropout takes an enabled drive out of "
					       "Operation enabled\n");
					break;
				}
				m_nSimDropout.store(m_nSimFaultJoint + 1, std::memory_order_release);
				printf("[FAULT] injected: J%d leaves Operation enabled in the next period (the drive-dropout "
				       "test)\n", m_nSimFaultJoint + 1);
				break;
			}
			if (!m_bRTControllerEnabled || m_pController == NULL)
			{
				printf("[FAULT] refused - the controller is off ('r')\n");
				break;
			}
			if (m_pS2 != NULL && m_nSimFaultWhat != 1)
			{
				printf("[FAULT] not with --arch S2: the torque of the law is on the R5 (SIM_FAULT_WHAT=state, dropout "
				       "and estop are)\n");
				break;
			}
			if (m_nSimFaultWhat == 1)
				m_nStateInject = m_bSimFaultPersist ? 2 : 1;
			else
				m_pController->InjectTorqueFault(m_nSimFaultJoint, m_bSimFaultPersist ? TRUE : FALSE);
			printf("[FAULT] injected: a non-finite %s of J%d %s\n",
			       m_nSimFaultWhat == 1 ? "measured angle" : "torque", m_nSimFaultJoint + 1,
			       m_bSimFaultPersist ? "in every cycle until 'r' (off)" : "in the next cycle");
			break;
		case 'g':
		case 'G':
			// gravity compensation: the running motion ends (JOINT TEST here,
			// TRACK or HOME in the Trajectory task)
			DBG_LOG_INFO(">>> controller: gravity compensation");
			StopMotion();
			break;
		case 'w':
		case 'W':
			// arm or disarm the hand-eye capture ('s')
			m_bCalibMode = !m_bCalibMode;
			if (m_bCalibMode)
				printf("\n================= CALIB CAPTURE: ON =================\n"
				       " 's' now WRITES %s/ :\n"
				       "   robot_poses.csv     (capture #1 TRUNCATES it)\n"
				       "   pose_rPe_<N>.yaml   next N = %d\n"
				       " 'w' again to disarm.\n"
				       "=====================================================\n\n",
				       m_cCalib.GetDir().c_str(), m_cCalib.GetCount());
			else
				printf("[CALIB] capture DISARMED - 's' only prints the pose\n");
			break;
		// the keyboard task handles 'q', 'm', 't' and '?' itself
		case 's':
		case 'S':
			if (m_pS2 != NULL)
			{
				// the pose is that of the law's last update, and the law here does not run
				printf("[TCP Pose] not with --arch S2: the control law is on the R5 (P0 or S1 for the hand-eye capture)\n");
				break;
			}
			m_pController->GetCurrentPose(m_Pose);
			// armed ('w'): the only two writers of the dataset
			if (m_bCalibMode)
			{
				SaveRobotPose();
				m_cCalib.Capture(m_Pose);
			}
			printf("%s", m_bCalibMode ? "[TCP Pose] *** CAPTURED ***\n"
			                          : "[TCP Pose] (print only - 'w' arms capture)\n");
			printf("  t = [%.6f, %.6f, %.6f]\n", m_Pose.m_position[0], m_Pose.m_position[1], m_Pose.m_position[2]);
			printf("  R = [%.6f, %.6f, %.6f]\n"
			       "      [%.6f, %.6f, %.6f]\n"
			       "      [%.6f, %.6f, %.6f]\n",
			       m_Pose.m_rotation(0,0), m_Pose.m_rotation(0,1), m_Pose.m_rotation(0,2),
			       m_Pose.m_rotation(1,0), m_Pose.m_rotation(1,1), m_Pose.m_rotation(1,2),
			       m_Pose.m_rotation(2,0), m_Pose.m_rotation(2,1), m_Pose.m_rotation(2,2));
			break;
		case 'k':
		case 'K':
			if (m_pController != NULL)
			{
				const bool bEn = !m_pController->m_bStickyEnable.load();
				m_pController->m_bStickyEnable = bEn;
				DBG_LOG_INFO("[HOLD] grav-comp hold %s (dead-band %.0f mrad)", bEn ? "ON" : "OFF - pure float",
				             CControllerFullDynamicsRT::HOLD_DB_RAD * 1e3);
				if (m_pS2 != NULL)
					QueueControl(bEn ? IPC_CMD_HOLD_ON : IPC_CMD_HOLD_OFF);
			}
			break;
		// the object menu of the camera application (paper, Sec. V-C): the
		// worker of the bridge prints the classes in view; a digit selects
		// one, and the arm follows it
		case 'p':
		case 'P':
			if (m_pBridge != NULL)
				m_pBridge->RequestMenu();
			else if (m_pSimCam != NULL)
				printf("[APP] the camera of the simulation has one object: 'y', 8 starts the application\n");
			else
				printf("[APP] no bridge (APP_BRIDGE=1 in the cfg, a build with ROS 2)\n");
			break;
		// JOINT TEST menu (paper, Sec. IV-A and V-A)
		case 'u':
		case 'U':
			if (m_pS2 != NULL)
			{
				printf("[JT] not with --arch S2: the JOINT TEST is a mode of the law, which is on the R5 (P0 or S1)\n");
				break;
			}
			printf("[JT] JOINT TEST - press 1-%d, any other key closes:\n"
			       "     1 fast, PD + g   2 fast, CTC   3 slow, CTC   4 slow, CTC + FF\n"
			       "     5 torque step (delay test)   6 breakaway (tau_s, sign test)   7 sine (rotor inertia)\n"
			       "     fast: dq [%.2f %.2f %.2f %.2f %.2f %.2f] rad, T %.1f s; "
			       "slow: dq [%.2f %.2f %.2f %.2f %.2f %.2f] rad, T %.1f s; dwell %.1f s\n",
			       (int)JT_MENU,
			       m_adJtDq[0][0], m_adJtDq[0][1], m_adJtDq[0][2], m_adJtDq[0][3], m_adJtDq[0][4], m_adJtDq[0][5],
			       m_adJtT[0],
			       m_adJtDq[1][0], m_adJtDq[1][1], m_adJtDq[1][2], m_adJtDq[1][3], m_adJtDq[1][4], m_adJtDq[1][5],
			       m_adJtT[1], m_dJtDwell);
			m_bJtMenu = true;
			break;
		// high-level tests (paper, Sec. V-B and V-C)
		case 'y':
		case 'Y':
			printf("[HL] high-level tests - press 1-%d, any other key closes:\n"
			       "     1 fixed goal   2 goal jump   3 goal noise (delta)   4 goal noise (delta = 0)\n"
			       "     5 reference check   6 HOME   7 record q_r (this session)\n"
			       "     8 camera application: goals from the camera through the bridge (%s), hover %.2f m, "
			       "beside the object x %+.2f y %+.2f m\n"
			       "     goal [%.3f %.3f %.3f] m from the tool at q_r; jump [%.3f %.3f %.3f] m at %.2f m; "
			       "noise %.1f mm at %.0f Hz for %.0f s; delta %.1f mm; friction FF %s\n",
			       (int)HL_MENU, m_pSimCam != NULL ? "here: the camera of the simulation" :
			       m_pBridge != NULL ? "up" : "not running", m_dAppHover, m_adAppHoverXY[0], m_adAppHoverXY[1],
			       m_adHlGoalOff[0], m_adHlGoalOff[1], m_adHlGoalOff[2],
			       m_adHlJump[0], m_adHlJump[1], m_adHlJump[2], m_dHlTrigger,
			       m_dHlNoise * 1e3, m_dHlNoiseHz, m_dHlNoiseT, m_dHlDelta * 1e3, m_bHlFF ? "on" : "off");
			if (m_nHlGoals > 0)
				printf("     1 runs %d random goals (HL_RAND_*), each from q_r, from goal %d on; 'x' stops\n",
				       m_nHlGoals, (m_nHlGoalIdx < m_nHlGoals ? m_nHlGoalIdx : 0) + 1);
			if (m_nHlJumps > 0)
				printf("     2 runs %d random goal jumps (HL_RAND_JUMP*), each from q_r, from jump %d on; 'x' stops\n",
				       m_nHlJumps, (m_nHlJumpIdx < m_nHlJumps ? m_nHlJumpIdx : 0) + 1);
			m_bHlMenu = true;
			break;
		default:
			break;
	}
}

BOOL
CRobotIndy7::IsMoving()
{
	for (CJoint* p : m_vJoints)
		if (p->IsMoving())
			return TRUE;
	return FALSE;
}

/*************************************************** the keyboard task ***/

namespace {
/* a line from the terminal, with the echo and the editing of the terminal */
bool ReadLine(char* apcBuf, size_t auLen)
{
	struct termios stOld, stNew;
	const bool bTty = (0 == tcgetattr(STDIN_FILENO, &stOld));
	if (bTty)
	{
		stNew = stOld;
		stNew.c_lflag |= (tcflag_t)(ICANON | ECHO);
		tcsetattr(STDIN_FILENO, TCSANOW, &stNew);
	}
	const bool bOk = (fgets(apcBuf, (int)auLen, stdin) != NULL);
	if (bTty)
		tcsetattr(STDIN_FILENO, TCSANOW, &stOld);
	return bOk;
}

/* a line of one letter (a key such as 'x' or 'e' typed at the prompt): the letter, else 0 */
char LineKey(const char* apcLine)
{
	const char* pc = apcLine;
	while (*pc == ' ' || *pc == '\t')
		pc++;
	const char c = *pc;
	if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z')))
		return 0;
	pc++;
	while (*pc == ' ' || *pc == '\t' || *pc == '\r' || *pc == '\n')
		pc++;
	return (*pc == '\0') ? c : 0;
}

/* up to anMax numbers of a line; the count */
int ParseNumbers(const char* apcLine, double* adOut, int anMax)
{
	int n = 0;
	const char* pc = apcLine;
	while (n < anMax)
	{
		while (*pc == ' ' || *pc == '\t' || *pc == ',')
			pc++;
		if (*pc == '\0' || *pc == '\n')
			break;
		char* pcEnd = NULL;
		const double d = strtod(pc, &pcEnd);
		if (pcEnd == pc)
			return -1;
		adOut[n++] = d;
		pc = pcEnd;
	}
	while (*pc == ' ' || *pc == '\t' || *pc == ',' || *pc == '\n')
		pc++;
	return (*pc == '\0') ? n : -1;
}
}

// a key letter typed at the prompt of 'm' or 't': the move is cancelled and
// the key acts ('q' ends the controller; 'm', 't' and '?' only cancel)
void
CRobotIndy7::PassKey(char acKey)
{
	printf("[MOVE] cancelled\n");
	if (acKey == 'q')
		StopTasks();
	else if (acKey != 'm' && acKey != 'M' && acKey != 't' && acKey != 'T' && acKey != '?')
		m_cKeyPress.store(acKey);
}

// 'm': six absolute joint angles [deg], each inside the joint limits of the
// URDF minus the margin of the high-level controller (HL_LIMIT_MARGIN); the
// Trajectory task moves there with the trajectory generator of HOME
BOOL
CRobotIndy7::ReadJointMove()
{
	if (!m_cTraj.IsInit())
	{
		printf("[MOVE] refused - the high-level controller is not available\n");
		return FALSE;
	}
	const CHighLevelRT::Params& stP = m_cTraj.HighLevel().GetParams();
	const int nDof = CHighLevelRT::DOF;
	printf("[MOVE] joint move: J1..J%d [deg], absolute; Enter alone cancels, a key letter (x, e, ...) acts as "
	       "the key\n", nDof);
	for (int i = 0; i < nDof; i++)
		printf("       J%d %+.1f .. %+.1f deg%s", i + 1, (stP.adLimLo[i] + stP.dMargin) * 180.0 / M_PI,
		       (stP.adLimHi[i] - stP.dMargin) * 180.0 / M_PI, (i % 3 == 2 || i == nDof - 1) ? "\n" : ";");
	printf("[MOVE] > ");
	fflush(stdout);
	char acLine[256];
	if (!ReadLine(acLine, sizeof(acLine)))
		return FALSE;
	if (const char cKey = LineKey(acLine))
	{
		PassKey(cKey);
		return FALSE;
	}
	double adDeg[CHighLevelRT::DOF];
	const int nRead = ParseNumbers(acLine, adDeg, nDof);
	if (nRead == 0)
	{
		printf("[MOVE] cancelled\n");
		return FALSE;
	}
	if (nRead != nDof)
	{
		printf("[MOVE] refused - %d numbers expected [deg]\n", nDof);
		return FALSE;
	}
	task_slots::ST_MOVE_REQ stReq;
	memset(&stReq, 0, sizeof(stReq));
	BOOL bOk = TRUE;
	for (int i = 0; i < nDof; i++)
	{
		const double dQ = adDeg[i] * M_PI / 180.0;
		const double dLo = stP.adLimLo[i] + stP.dMargin, dHi = stP.adLimHi[i] - stP.dMargin;
		if (!std::isfinite(dQ) || dQ < dLo || dQ > dHi)
		{
			printf("[MOVE] refused - J%d %.1f deg outside %+.1f .. %+.1f deg (the joint limit minus %.2f rad)\n",
			       i + 1, adDeg[i], dLo * 180.0 / M_PI, dHi * 180.0 / M_PI, stP.dMargin);
			bOk = FALSE;
		}
		stReq.adTarget[i] = dQ;
	}
	if (!bOk)
		return FALSE;
	stReq.eKind = task_slots::eMoveJoint;
	m_moveSlot.Write(stReq);
	return TRUE;
}

// 't': a position of the tool in the base frame [mm]; refused if the IK of
// the high-level controller does not reach it from q_r (the reach of the
// arm inside its joint limits minus the margin). The Trajectory task then
// runs TRACK on goals of the operator, as with a goal of the camera.
BOOL
CRobotIndy7::ReadTaskMove()
{
	if (m_pKeyIk == NULL)
	{
		printf("[MOVE] refused - the high-level controller is not available\n");
		return FALSE;
	}
	printf("[MOVE] task move: the tool position x y z [mm] in the base frame (orientation free); Enter alone "
	       "cancels, a key letter (x, e, ...) acts as the key\n[MOVE] > ");
	fflush(stdout);
	char acLine[256];
	if (!ReadLine(acLine, sizeof(acLine)))
		return FALSE;
	if (const char cKey = LineKey(acLine))
	{
		PassKey(cKey);
		return FALSE;
	}
	double adMm[3];
	const int nRead = ParseNumbers(acLine, adMm, 3);
	if (nRead == 0)
	{
		printf("[MOVE] cancelled\n");
		return FALSE;
	}
	if (nRead != 3 || !std::isfinite(adMm[0]) || !std::isfinite(adMm[1]) || !std::isfinite(adMm[2]))
	{
		printf("[MOVE] refused - x y z expected [mm]\n");
		return FALSE;
	}
	const double adGoal[3] = { adMm[0] * 1e-3, adMm[1] * 1e-3, adMm[2] * 1e-3 };
	double adQ[CHighLevelRT::DOF];
	int nIt = 0;
	double dErr = 0.0;
	if (FALSE == m_pKeyIk->SolveIk(adGoal, adQ, &nIt, &dErr))
	{
		printf("[MOVE] refused - (%.1f, %.1f, %.1f) mm is out of reach: the IK ends %.1f mm away after %d "
		       "iterations\n", adMm[0], adMm[1], adMm[2], dErr * 1e3, nIt);
		return FALSE;
	}
	task_slots::ST_MOVE_REQ stReq;
	memset(&stReq, 0, sizeof(stReq));
	for (int k = 0; k < 3; k++)
		stReq.adTarget[k] = adGoal[k];
	stReq.eKind = task_slots::eMoveTask;
	printf("[MOVE] reachable (IK: %d iterations, %.3f mm); joints [deg] %.1f %.1f %.1f %.1f %.1f %.1f\n", nIt,
	       dErr * 1e3, adQ[0] * 180.0 / M_PI, adQ[1] * 180.0 / M_PI, adQ[2] * 180.0 / M_PI, adQ[3] * 180.0 / M_PI,
	       adQ[4] * 180.0 / M_PI, adQ[5] * 180.0 / M_PI);
	m_moveSlot.Write(stReq);
	return TRUE;
}

void
proc_keyboard_control(void* apRobot)
{
	CRobotIndy7* pRobot = (CRobotIndy7*)apRobot;
	pRobot->PrintHelp();
	while (!pRobot->CheckStopTask())
	{
		const int nKey = getche();
		if (nKey == EOF)
		{
			printf("[KEY] the input has ended - the keys are off ('kill -INT' ends the controller)\n");
			break;
		}
		const char cKey = (char)nKey;
		// escape sequences (arrow keys, \033[X) are ignored
		if (cKey == '\033')
		{
			getche();
			getche();
			continue;
		}
		// a newline carries no command: a piped "u\n" (or Enter) would
		// otherwise overwrite the key before the Dynamics task reads it
		if (cKey == '\n' || cKey == '\r')
			continue;
		if (cKey == 'q')
		{
			pRobot->StopTasks();
			break;
		}
		// the tools that read a line: here, off the real-time tasks
		if (cKey == 'm' || cKey == 'M')
		{
			printf("\n");
			pRobot->ReadJointMove();
			continue;
		}
		if (cKey == 't' || cKey == 'T')
		{
			printf("\n");
			pRobot->ReadTaskMove();
			continue;
		}
		if (cKey == '?')
		{
			printf("\n");
			pRobot->PrintHelp();
			continue;
		}
		pRobot->m_cKeyPress.store(cKey);
	}
	DBG_LOG_INFO("(proc_keyboard_control) task ended");
}

void
CRobotIndy7::SaveRobotPose()
{
	char acPath[512];
	snprintf(acPath, sizeof(acPath), "%s/robot_poses.csv", m_cCalib.GetDir().c_str());
	mkdir(m_cCalib.GetDir().c_str(), 0777);
	m_nPoseCapture++;

	FILE* fp;
	if (m_nPoseCapture == 1)
	{
		fp = fopen(acPath, "w");
		if (!fp) { DBG_LOG_ERROR("SaveRobotPose: cannot open %s", acPath); m_nPoseCapture--; return; }
		fprintf(fp, "capture,tx,ty,tz,r00,r01,r02,r10,r11,r12,r20,r21,r22\n");
	}
	else
	{
		fp = fopen(acPath, "a");
		if (!fp) { DBG_LOG_ERROR("SaveRobotPose: cannot open %s", acPath); m_nPoseCapture--; return; }
	}
	const auto& p = m_Pose.m_position;
	const auto& R = m_Pose.m_rotation;
	fprintf(fp, "%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
	        m_nPoseCapture, p[0], p[1], p[2], R(0,0), R(0,1), R(0,2), R(1,0), R(1,1), R(1,2), R(2,0), R(2,1), R(2,2));
	fclose(fp);
	DBG_LOG_INFO("[SaveRobotPose] #%d saved: t=[%.4f, %.4f, %.4f]", m_nPoseCapture, p[0], p[1], p[2]);
	printf("[robot_poses] #%d saved -> %s\n", m_nPoseCapture, acPath);
}
