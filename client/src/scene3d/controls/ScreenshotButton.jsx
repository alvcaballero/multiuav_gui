import PhotoCameraIcon from '@mui/icons-material/PhotoCamera';
import Scene3DControl from './registry/Scene3DControl';
import ControlButton from './ControlButton';

const ScreenshotButton = () => {
  const handleScreenshot = () => {
    window.dispatchEvent(new CustomEvent('scene-screenshot'));
  };

  return (
    <Scene3DControl corner="top-right">
      <ControlButton title="Screenshot 3D scene" onClick={handleScreenshot}>
        <PhotoCameraIcon fontSize="small" />
      </ControlButton>
    </Scene3DControl>
  );
};

export default ScreenshotButton;
