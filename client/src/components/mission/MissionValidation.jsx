import { useEffect, useLayoutEffect, useRef, useState } from 'react';
import { Alert, Box, Button, List, ListItemButton, Stack, Typography } from '@mui/material';
import FactCheckIcon from '@mui/icons-material/FactCheck';
import { checkMission } from '../../common/util/fetchs';
import { problemWhere as whereOf } from '../../common/util/missionProblems';
import { useCatch } from '../../reactHelper';

const AUTO_VALIDATE_DEBOUNCE_MS = 800;

// The Validate button of the mission editor and what it found. The rules are the server's
// (models/mission/missionValidator.js), the same a load is refused with: nothing is decided here.
// Re-runs automatically (debounced) as the plan changes so errors show up right on the tasks/WPs.
const MissionValidation = ({ mission, onSelect, onProblems }) => {
  const [result, setResult] = useState(null);
  const [checking, setChecking] = useState(false);
  const seqRef = useRef(0);
  const onProblemsRef = useRef(onProblems);
  useLayoutEffect(() => {
    onProblemsRef.current = onProblems;
  });

  useEffect(() => {
    setResult(null);
    onProblemsRef.current?.([]);
    if (!mission?.route?.length) return undefined;

    const seq = ++seqRef.current;
    const timer = setTimeout(async () => {
      setChecking(true);
      try {
        const next = await checkMission(mission);
        if (seq !== seqRef.current) return;
        setResult(next);
        onProblemsRef.current?.(next?.problems ?? []);
      } catch {
        // Silent during background edits: the explicit Validate button surfaces transport errors.
      } finally {
        if (seq === seqRef.current) setChecking(false);
      }
    }, AUTO_VALIDATE_DEBOUNCE_MS);

    return () => clearTimeout(timer);
  }, [mission]);

  const handleCheck = useCatch(async () => {
    const seq = ++seqRef.current;
    setChecking(true);
    try {
      const next = await checkMission(mission);
      if (seq !== seqRef.current) return;
      setResult(next);
      onProblemsRef.current?.(next?.problems ?? []);
    } finally {
      if (seq === seqRef.current) setChecking(false);
    }
  });

  // The route a problem points at, by its task id, so a click opens it (and its waypoint).
  const select = (problem) => {
    const routeIndex = mission.route.findIndex((r) => r.task_id === problem.task);
    if (routeIndex >= 0) onSelect(routeIndex, problem.wp);
  };

  const errors = result?.problems.filter((p) => p.level === 'error') ?? [];
  const warnings = result?.problems.filter((p) => p.level === 'warning') ?? [];

  return (
    <Stack spacing={1}>
      <Button
        variant="outlined"
        fullWidth
        startIcon={<FactCheckIcon />}
        disabled={checking}
        onClick={handleCheck}
      >
        {checking ? 'Validating…' : 'Validate plan'}
      </Button>
      {result && errors.length === 0 && (
        <Alert severity={warnings.length ? 'warning' : 'success'}>
          {warnings.length
            ? 'It can be loaded, with warnings'
            : 'Valid: every device can fly what it is given'}
        </Alert>
      )}
      {result && errors.length > 0 && (
        <Alert severity="error">
          {`${errors.length} problem${errors.length > 1 ? 's' : ''}: the server will refuse to load it`}
        </Alert>
      )}
      {result?.problems.length > 0 && (
        <List dense disablePadding>
          {[...errors, ...warnings].map((problem, i) => (
            <ListItemButton
              key={`${whereOf(problem)}-${i}`}
              onClick={() => select(problem)}
              sx={{ alignItems: 'flex-start', px: 1 }}
            >
              <Box>
                <Typography
                  variant="caption"
                  color={problem.level === 'error' ? 'error' : 'warning.main'}
                  sx={{ fontWeight: 600 }}
                >
                  {whereOf(problem) || 'plan'}
                </Typography>
                <Typography variant="body2">{problem.message}</Typography>
              </Box>
            </ListItemButton>
          ))}
        </List>
      )}
    </Stack>
  );
};

export default MissionValidation;
