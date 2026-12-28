import RobotStudioApp from "../../../apps/robot-studio/app/RobotStudioApp";

export const metadata = {
  title: "Robot Studio — RecoverGraph",
  description: "A hardware-agnostic robot operator workspace for local runtime, camera, calibration and supervised control.",
};

export default function StudioPage() {
  return <RobotStudioApp />;
}
