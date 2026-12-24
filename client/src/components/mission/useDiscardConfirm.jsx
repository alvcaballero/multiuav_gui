import { useState } from 'react';
import { useStore } from 'react-redux';
import {
  Button,
  Dialog,
  DialogActions,
  DialogContent,
  DialogContentText,
  DialogTitle,
} from '@mui/material';

import { hasUnsavedWork } from '../../common/util/commandRule';

// The question before the operator's own action replaces a plan that exists only in the editor.
//
// Returns `confirmDiscard` (resolves true at once when there is nothing to lose) and `discardDialog`, an element the
// caller must render.
export function useDiscardConfirm() {
  const store = useStore();
  const [answer, setAnswer] = useState(null); // (boolean) => void while the dialog is open

  const confirmDiscard = () => {
    if (!hasUnsavedWork(store.getState().mission)) return Promise.resolve(true);
    return new Promise((resolve) => {
      setAnswer(() => (discard) => {
        setAnswer(null);
        resolve(discard);
      });
    });
  };

  const discardDialog = (
    <Dialog open={answer != null} onClose={() => answer?.(false)} maxWidth="xs" fullWidth>
      <DialogTitle>Discard unsaved plan?</DialogTitle>
      <DialogContent>
        <DialogContentText>
          The plan on screen has changes that are not stored. They will be lost.
        </DialogContentText>
      </DialogContent>
      <DialogActions>
        <Button autoFocus onClick={() => answer?.(false)}>
          Keep editing
        </Button>
        <Button color="warning" variant="contained" onClick={() => answer?.(true)}>
          Discard
        </Button>
      </DialogActions>
    </Dialog>
  );

  return { confirmDiscard, discardDialog };
}
