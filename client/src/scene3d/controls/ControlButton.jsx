import { controlButtonStyle, controlSurfaceStyle } from './controlStyles';

// A single-button control with MapLibre's look (the 2D map's layers or print button): a 29 px white box and a
// small dark icon. Pass the icon as a child with fontSize="small"; it takes the button's colour.
const ControlButton = ({ title, onClick, children }) => (
  <div style={controlSurfaceStyle}>
    <button
      type="button"
      title={title}
      aria-label={title}
      style={controlButtonStyle}
      onClick={onClick}
    >
      {children}
    </button>
  </div>
);

export default ControlButton;
