import { memo, useState } from 'react';
import { Box, Button, ButtonBase, CircularProgress, Collapse, Typography } from '@mui/material';
import ExpandMoreIcon from '@mui/icons-material/ExpandMore';
import { MONO_FONT, OFFSCREEN_SKIP } from './chatTheme';
import { PayloadBlock, FormattedPayload } from './CodeBlock';
import { showMission } from './showMission';
import {
  getCachedResultSummary,
  getMessageView,
  getPrettyJson,
} from '../../common/util/chatMessage';
import { displayToolName } from '../../common/util/inputRequest';

/**
 * The blocks of the "classic" look: what the panel drew before the redesign of 2026-10-22. A
 * collapsible row with a 4px coloured edge on the left, a bold monospace label and the time pinned
 * right. A tool call is TWO of them — "Run: name" (blue) and its "Result" (green, red on error) —
 * where the current look has one row for both.
 *
 * The colours are the panel theme's (`running`, `success`, `error`, `grey`), so the blocks follow
 * the variant's palette. This file is only drawn when `theme.chatVariant === 'classic'`.
 */

// A collapsed block is the 36px header plus its margins.
const blockRowSx = { ...OFFSCREEN_SKIP, containIntrinsicSize: 'auto 44px' };

const ClassicBlock = ({ edge, label, labelColor, timestampLabel, extra, children }) => {
  const [open, setOpen] = useState(false);

  return (
    <Box
      sx={{
        borderLeft: 4,
        borderLeftColor: edge,
        bgcolor: 'background.paper',
        my: 0.5,
        flexShrink: 0,
        ...blockRowSx,
      }}
    >
      <Box sx={{ display: 'flex', alignItems: 'center' }}>
        <ButtonBase
          onClick={() => setOpen((value) => !value)}
          aria-expanded={open}
          sx={{
            flex: 1,
            minWidth: 0,
            height: 36,
            px: 1,
            gap: 1,
            justifyContent: 'flex-start',
            textAlign: 'left',
          }}
        >
          <Typography
            noWrap
            sx={{
              color: labelColor,
              fontFamily: MONO_FONT,
              fontWeight: 700,
              fontSize: '0.85rem',
              minWidth: 0,
            }}
          >
            {label}
          </Typography>
          {extra?.start}
          <Box sx={{ flex: 1 }} />
          {timestampLabel && (
            <Typography sx={{ color: 'text.disabled', fontSize: '0.65rem', flexShrink: 0 }}>
              {timestampLabel}
            </Typography>
          )}
          <ExpandMoreIcon
            sx={{
              fontSize: 18,
              color: 'action.active',
              transition: 'transform 120ms',
              transform: open ? 'rotate(180deg)' : 'none',
            }}
          />
        </ButtonBase>
        {extra?.end}
      </Box>
      <Collapse in={open} unmountOnExit>
        <Box sx={{ py: 1, pl: 2, pr: 1, display: 'grid', gap: 1 }}>{children}</Box>
      </Collapse>
    </Box>
  );
};

/** "Thinking process": the model's reasoning, behind a grey edge. */
export const ClassicReasoning = ({ content }) => (
  <ClassicBlock edge="grey.500" label="THINKING PROCESS" labelColor="text.secondary">
    <Typography
      component="div"
      sx={{
        color: 'text.secondary',
        whiteSpace: 'pre-wrap',
        fontFamily: MONO_FONT,
        fontSize: '0.8rem',
      }}
    >
      {content}
    </Typography>
  </ClassicBlock>
);

/**
 * A tool call and its result as the two blocks the classic look draws. `running` is the caller's
 * knowledge (the turn is still open and this call has no result), as in `ToolCallRow`.
 */
const ClassicToolCall = ({ call, output, running = false }) => {
  const callView = call ? getMessageView(call) : null;
  const outputView = output ? getMessageView(output) : null;

  const name = displayToolName(callView?.name ?? outputView?.name) ?? 'tool';
  const args = callView?.content;
  const result = outputView?.content;
  const { summary, hasError } = outputView
    ? getCachedResultSummary(result)
    : { summary: null, hasError: false };

  const imageSrc = result?.image_data
    ? `data:${result.mime_type || 'image/jpeg'};base64,${result.image_data}`
    : null;
  const canShowMission =
    Boolean(args?.missionPlanId || args?.missionPlanid) ||
    (name === 'validate_mission' && Boolean(args?.mission));

  return (
    <>
      {call && (
        <ClassicBlock
          edge="running.main"
          label={`Run: ${name}`}
          labelColor="running.text"
          timestampLabel={callView.timestampLabel}
          extra={{
            start: running && <CircularProgress size={12} thickness={5} />,
            end: canShowMission && (
              <Button
                variant="contained"
                color="success"
                size="small"
                onClick={() => showMission(args, name)}
                sx={{ mr: 1, flexShrink: 0 }}
              >
                Show mission
              </Button>
            ),
          }}
        >
          <PayloadBlock label="Input" value={getPrettyJson(args)} />
        </ClassicBlock>
      )}
      {imageSrc && (
        <Box
          component="img"
          src={imageSrc}
          alt={`${name} result`}
          sx={{ maxWidth: '100%', maxHeight: 320, display: 'block', borderRadius: 1, my: 0.5 }}
        />
      )}
      {output && (
        <ClassicBlock
          edge={hasError ? 'error.main' : 'success.main'}
          label={summary}
          labelColor={hasError ? 'error.text' : 'success.text'}
          timestampLabel={outputView.timestampLabel}
        >
          <FormattedPayload label="Output" content={result} />
        </ClassicBlock>
      )}
    </>
  );
};

export default memo(ClassicToolCall);
