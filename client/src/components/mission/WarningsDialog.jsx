import {
  Button,
  Dialog,
  DialogActions,
  DialogContent,
  DialogContentText,
  DialogTitle,
} from '@mui/material';

import { problemWhere } from '../../common/util/missionProblems';

// What the server found and did not refuse, told after a load or a launch. Open while there is any.
const WarningsDialog = ({ title, warnings, onClose }) => (
  <Dialog open={warnings.length > 0} onClose={onClose} maxWidth="sm" fullWidth>
    <DialogTitle>{title}</DialogTitle>
    <DialogContent>
      <DialogContentText component="div">
        {warnings.map((warning, i) => (
          <div key={`${problemWhere(warning)}-${i}`}>
            <strong>{problemWhere(warning) || warning.device || 'plan'}</strong>: {warning.message}
          </div>
        ))}
      </DialogContentText>
    </DialogContent>
    <DialogActions>
      <Button autoFocus onClick={onClose}>
        OK
      </Button>
    </DialogActions>
  </Dialog>
);

export default WarningsDialog;
