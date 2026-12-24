import {
  Button,
  Dialog,
  DialogActions,
  DialogContent,
  DialogContentText,
  DialogTitle,
} from '@mui/material';

// What the server's preflight refused (409 `problems`), one per line. Open while there are any. Its warnings travel
// with them but refused nothing: they are left out.
const ProblemsDialog = ({ title, problems, onClose }) => (
  <Dialog open={problems.length > 0} onClose={onClose} maxWidth="sm" fullWidth>
    <DialogTitle>{title}</DialogTitle>
    <DialogContent>
      <DialogContentText component="div">
        {problems
          .filter((problem) => problem.level !== 'warning')
          .map((problem, i) => (
            <div key={`${problem.code}-${problem.task}-${problem.device}-${i}`}>
              {problem.message}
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

export default ProblemsDialog;
