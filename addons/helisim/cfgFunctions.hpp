// recompile = 1 UNCONDITIONALLY - this is what makes -filePatching work.
//
// This was previously gated behind `#ifdef __A3_DEBUG__`, which is DEAD CODE under HEMTT:
// __A3_DEBUG__ is one of HEMTT's "runtime macros", hardcoded to the value 0 in a lookup
// the #ifdef existence check never consults (libs/preprocessor/src/defines.rs). It cannot
// be defined - there is no project.toml key, no CLI flag, and no per-command scoping - so
// the #else branch always won and every function was built with recompile = 0.
//
// With recompile = 0 the engine compiles each function once and caches it forever, so a
// patched .sqf on disk is never re-read: file patching appears completely broken even with
// -filePatching enabled, correct addon junctions, and bytecode stripped from the PBO. There
// is no error; edits are simply ignored.
//
// Cost of leaving this on for release: effectively nothing. Without -filePatching there is
// no loose file to find, so the engine compiles the PBO's copy once at mission start exactly
// as it did before. This mirrors how CBA/ACE handle their dev-recompile switch (a runtime
// gate rather than a rapify-time define), adapted to a CfgFunctions-based project.
//
// NOTE: file patching only overrides paths that already exist in the built PBO - adding a
// BRAND NEW .sqf still requires a rebuild.
#define R recompile = 1

class CfgFunctions
{
    class bmkhs_helisim_project
    {
        tag = "bmkhs";
        class actuator {
            file = "\bmkhs_helisim\functions\actuator";
            class actuator {R;};
            class actuatorGetLagCoefA {R;};
            class actuatorGetLagCoefB {R;};
            class actuatorLag {R;};
            class actuatorVariables {R;};
        };
        class aeroSurface {
            file = "\bmkhs_helisim\functions\aeroSurface";
            class aeroSurface {R;};
            class aeroSurfaceAddForce {R;};
            class aeroSurfaceGroup {R;};
        };
        class wing {
            file = "\bmkhs_helisim\functions\wing";
            class wing {R;};
            class wingUpdate {R;};
            class wingVariables {R;};
        };
        class airfoil {
            file = "\bmkhs_helisim\functions\airfoil";
            class airfoilCoefs {R;};
            class airfoilGet {R;};
            class airfoilVariables {R;};
        };
        class core {
            file = "\bmkhs_helisim\functions\core";
            class coreConfig {R;};
            class coreInit {R;};
            class coreNetReceive {R;};
            class coreNetSend {R;};
            class corePlaceEmpty {R;};
            class coreUpdate  {R;};
            class coreUpdateFlightModel {R;};
        };
        class dll {
            file = "\bmkhs_helisim\functions\dll";
            class dllApply {R;};
            class dllCall {R;};
            class dllConfigText {R;};
            class dllNames {R;};
            class dllSettings {R;};
            class dllStart {R;};
            class dllState {R;};
            class dllSwitch {R;};
            class dllTell {R;};
            class dllUpdate {R;};
        };
        class engDisplay {
            file = "\bmkhs_helisim\functions\engDisplay";
            class engDisplayUpdate {R;};
        };
        class fmDebug {
            file = "\bmkhs_helisim\functions\fmDebug";
            class fmDebugUpdate {R;};
            class fmDebugVariables {R;};
        };
        class ctrlVis {
            file = "\bmkhs_helisim\functions\ctrlVis";
            class ctrlVisToggle {R;};
            class ctrlVisUpdate {R;};
        };
        class damage {
            file = "\bmkhs_helisim\functions\damage";
            class damageApply {R;};
            class damageCount {R;};
            class damageGet {R;};
            class damageGStress {R;};
            class damageSet {R;};
            class damageVariables {R;};
        };
        class event {
            file = "\bmkhs_helisim\functions\event";
            class eventGetIn {R;};
        };
        class engine {
            file = "\bmkhs_helisim\functions\engine";
            class engineUpdate {R;};
            class engineGovernor {R;};
            class engineDamage {R;};
            class engineFuelAvail {R;};
            class engineSeedLoad {R;};
            class engineSayRunning {R;};
            class engineSeedRunning {R;};
            class engineVariables {R;};
        };
        class engineGasTurbine {
            file = "\bmkhs_helisim\functions\engine\gasTurbine";
            class gasTurbineStarter {R;};
            class gasTurbineCompressor {R;};
            class gasTurbineCombustor {R;};
            class gasTurbineCompressorTurbine {R;};
        };
        class engineTurboShaft {
            file = "\bmkhs_helisim\functions\engine\turboShaftEngine";
            class turboShaftEngine {R;};
            class turboShaftEngineSteadyState {R;};
            class turboShaftPowerTurbine {R;};
        };
        class environment {
            file = "\bmkhs_helisim\functions\environment";
            class environment {R;};
            class environmentGusts {R;};
            class environmentVariables {R;};
            class environmentWeather {R;};
            class environmentWetBulb {R;};
        };
        class fmc  {
            file = "\bmkhs_helisim\functions\fmc";
            class fmc {R;};
            class fmcAttitudeHold {R;};
            class fmcAltitudeHold {R;};
            class fmcAltitudeHoldEnable {R;};
            class fmcAttitudeHoldEnable {R;};
            class fmcControlMixing {R;};
            class fmcFdMode {R;};
            class fmcFdStep {R;};
            class fmcFdSync {R;};
            class fmcFdTarget {R;};
            class fmcFlightDirector {R;};
            class fmcSetChannel {R;};
            class fmcHeadingHold {R;};
            class fmcHoldModesDisable {R;};
            class fmcSas {R;};
            class fmcVariables {R;};
        };
        class trim  {
            file = "\bmkhs_helisim\functions\trim";
            class trimBeepKey {R;};
            class trimForceHold {R;};
            class trimForceRelease {R;};
            class trimForceReset {R;};
            class trimForceSet {R;};
            class trimForces {R;};
            class trimSeedRunning {R;};
            class trimSeedVelocity {R;};
            class trimSolve {R;};
            class trimUpdate {R;};
            class trimVariables {R;};
        };
        class prestonAi {
            file = "\bmkhs_helisim\functions\prestonAi";
            class preston {R;};
            class prestonPilot {R;};
            class prestonVariables {R;};
        };
        class fuel {
            file = "\bmkhs_helisim\functions\fuel";
            class fuelTankVarName {R;};
            class fuelLeak {R;};
            class fuelMgmtUpdate {R;};
            class fuelSet {R;};
            class fuelTransfer {R;};
            class fuelTransferAux {R;};
            class fuelUpdate {R;};
            class fuelVariables {R;};
        };
        class fuselage {
            file = "\bmkhs_helisim\functions\fuselage";
            class fuselageUpdate {R;};
            class fuselageFront {R;};
            class fuselageSide {R;};
            class fuselageTop {R;};
            class fuselageVariables {R;};
        };
        class controls {
            file = "\bmkhs_helisim\functions\controls";
            class control {R;};
            class controlAllowed {R;};
            class controlCrewAllowed {R;};
            class controlCrewSet {R;};
            class controlPublish {R;};
            class controlSet {R;};
            class controlsRelease {R;};
            class controlsUpdate {R;};
            class controlsVariables {R;};
        };
        class input {
            file = "\bmkhs_helisim\functions\input";
            class inputAnalogHandler {R;};
            class inputCenterTrimMode {R;};
            class inputControlHandle {R;};
            class inputWrite {R;};
            class inputToRotors {R;};
            class inputMouseOnCamera {R;};
            class inputRead {R;};
            class inputScheme {R;};
            class inputUpdate {R;};
            class inputPowerRoom {R;};
            class inputFromTrim {R;};
            class inputFromNeutral {R;};
            class inputCyclic {R;};
            class inputVariables {R;};
            class inputNonAnalogHandler {R;};
            class stickyInterrupt {R;};
        };
        class inputKeyboard {
            file = "\bmkhs_helisim\functions\input\keyboard";
            class inputAutoPedal {R;};
            class inputAutoTaxi {R;};
            class inputProportionalCollective {R;};
            class inputTurnPedal {R;};
            class inputRateCommand {R;};
        };
        class mass {
            file = "\bmkhs_helisim\functions\mass";
            class massUpdate {R;};
            class massVariables {R;};
            class massUpdateStation {R;};
        };
        class math {
            file = "\bmkhs_helisim\functions\math";
            class mathBuildInterpGrid {R;};
            class mathGetArea {R;};
            class mathIsInf {R;};
            class mathIsNan {R;};
            class mathLinearInterp {R;};
            class mathLinearInterp2D {R;};
            class mathLinearInterpFromCenter {R;};
            class mathRotateVector {R;};
            class mathSolveLinear {R;};
            class mathVectorRotate {R;};
            class mathVectorRotateAroundAxis {R;};
        };
        class pid {
            file = "\bmkhs_helisim\functions\pid";
            class pidCreate {R;};
            class pidReset {R;};
            class pidRun {R;};
        };
        class util {
            file = "\bmkhs_helisim\functions\util";
            class utilAddForce {R;};
            class utilConfigError {R;};
            class utilCrewSeat {R;};
            class utilSmooth {R;};
            class utilNotify {R;};
            class utilNotifyRegister {R;};
            class utilGateOpen {R;};
            class utilSeed {R;};
            class utilSetArrayVariable {R;};
            class utilSetMultiArrayVariable {R;};
            class utilUpdateNetworkGlobal {R;};
        };
        class debug {
            file = "\bmkhs_helisim\functions\debug";
            class debugDrawCircle {R;};
            class debugDrawCross {R;};
            class debugDrawLine {R;};
            class debugFlightLog {R;};
            class debugPackCostAdd {R;};
        };
        class mathQuaternion {
            file = "\bmkhs_helisim\functions\math\quaternion";
            class quaternion {R;};
            class quaternionConjugate {R;};
            class quaternionFromVec3 {R;};
            class quaternionMultiply {R;};
            class quaternionNormalize {R;};
        };
        class rotor {
            file = "\bmkhs_helisim\functions\rotor";
            class rotor {R;};
            class rotorBlade {R;};
            class rotorBladeAddForce {R;};
            class rotorBladeAngles {R;};
            class rotorBladeElement {R;};
            class rotorBladeElementGroup {R;};
            class rotorConeDynamics {R;};
            class rotorControl {R;};
            class rotorDamageSolver {R;};
            class rotorDynamicStallSolver {R;};
            class rotorGroundEffectSolver {R;};
            class rotorInducedFlowSolver {R;};
            class rotorFinBlockageSolver {R;};
            class rotorInducedLossSolver {R;};
            class rotorMomentumSolver {R;};
            class rotorWakeSolver {R;};
            class rotorWakeTables {R;};
            class rotorYawedFlowSolver {R;};
            class rotorFlapDynamics {R;};
            class rotorUpdate {R;};
            class rotorVariables {R;};
        };
        class effects {
            file = "\bmkhs_helisim\functions\effects";
            class rotorEffects {R;};
            class damageEffects {R;};
        };
        class rigidBody {
            file = "\bmkhs_helisim\functions\rigidBody";
            class rigidBodyContact {R;};
            class rigidBodyMoved {R;};
            class rigidBodyUpdate {R;};
            class rigidBodyVariables {R;};
        };
        class state {
            file = "\bmkhs_helisim\functions\state";
            class stateAeroValues {R;};
            class stateAccelerations {R;};
            class stateVariables {R;};
            class stateDeltaTime {R;};
            class stateAltitude {R;};
            class stateRtrRpm {R;};
            class stateVelocities {R;};
            class stateOnGround {R;};
        };
        class suspension {
            file = "\bmkhs_helisim\functions\suspension";
            class suspensionCastor {R;};
            class suspensionDebug {R;};
            class suspensionPlace {R;};
            class suspensionPlane {R;};
            class suspensionUpdate {R;};
            class suspensionVariables {R;};
            class suspensionWheel {R;};
        };
        class systems {
            file = "\bmkhs_helisim\functions\systems";
            class systemCircuit {R;};
            class systemCircuitFeed {R;};
            class systemCircuitState {R;};
            class systemConsumer {R;};
            class systemConverter {R;};
            class systemProducer {R;};
            class systemStorage {R;};
            class systemTorque {R;};
            class systemsComponents {R;};
            class systemsDebug {R;};
            class systemsSolve {R;};
            class systemsUpdate {R;};
            class systemsVariables {R;};
        };
        class systemsApu {
            file = "\bmkhs_helisim\functions\systems\apu";
            class apu {R;};
            class apuVariables {R;};
        };
        class systemsRepair {
            file = "\bmkhs_helisim\functions\systems\repair";
            class repair {R;};
        };
        class transmission {
            file = "\bmkhs_helisim\functions\transmission";
            class transmissionLoss {R;};
            class transmissionUpdate {R;};
            class transmissionVariables {R;};
        };
        class utility {
            file = "\bmkhs_helisim\functions";
        };
    };
};
