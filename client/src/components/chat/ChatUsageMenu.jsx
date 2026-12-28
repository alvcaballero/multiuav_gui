import { useState } from 'react';
import { Box, ButtonBase, LinearProgress, Popover, Tooltip, Typography } from '@mui/material';
import DataUsageIcon from '@mui/icons-material/DataUsage';
import { kickerSx, titleBarButtonSx } from './chatTheme';
import { cachedPercent, formatTokens } from '../../common/util/chatUsage';

const plural = (count, word) => `${count} ${word}${count === 1 ? '' : 's'}`;

const UsageRow = ({ label, value, detail, strong }) => (
  <Box sx={{ display: 'flex', alignItems: 'baseline', gap: 1, px: 1, py: 0.375 }}>
    <Typography sx={{ flex: 1, fontSize: 13, fontWeight: strong ? 600 : 400 }}>{label}</Typography>
    {detail && <Typography sx={{ fontSize: 12, color: 'text.secondary' }}>{detail}</Typography>}
    <Typography
      sx={{ fontSize: 13, fontWeight: strong ? 600 : 500, fontVariantNumeric: 'tabular-nums' }}
    >
      {value}
    </Typography>
  </Box>
);

/** What the last request sent, against the most the model takes: how much room the chat has left. */
const ContextRow = ({ context }) => (
  <Box
    sx={{
      mt: 0.5,
      py: 0.5,
      borderTop: 1,
      borderColor: 'divider',
      ...(context.warning && { bgcolor: 'warning.tint', color: 'warning.text' }),
    }}
  >
    <UsageRow
      label="Context"
      detail={context.limit ? `of ${formatTokens(context.limit)} (${context.percent}%)` : null}
      value={formatTokens(context.tokens)}
    />
    {context.percent !== null && (
      <LinearProgress
        variant="determinate"
        aria-label="Context used"
        value={Math.min(context.percent, 100)}
        color={context.warning ? 'warning' : 'primary'}
        sx={{ mx: 1, mt: 0.25, borderRadius: '2px' }}
      />
    )}
  </Box>
);

const TurnRow = ({ turn }) => (
  <Box component="li" sx={{ px: 1, py: 0.5 }}>
    <Box sx={{ display: 'flex', alignItems: 'baseline', gap: 1 }}>
      <Typography noWrap sx={{ flex: 1, minWidth: 0, fontSize: 13 }}>
        {[`#${turn.number}`, turn.agent].filter(Boolean).join(' · ')}
      </Typography>
      <Typography sx={{ fontSize: 13, fontWeight: 500, fontVariantNumeric: 'tabular-nums' }}>
        {formatTokens(turn.total)}
      </Typography>
    </Box>
    <Typography noWrap title={turn.model} sx={{ fontSize: 12, color: 'text.secondary' }}>
      {[
        plural(turn.requests, 'request'),
        `${formatTokens(turn.input)} in (${cachedPercent(turn)}% cached)`,
        `${formatTokens(turn.output)} out`,
      ].join(' · ')}
    </Typography>
  </Box>
);

/**
 * The tokens the open chat has spent: the total on the title bar, where they went in the popover.
 * The total alone misleads: every request of a tool loop sends the whole context again, so most of a
 * big number is usually cached input.
 */
const ChatUsageMenu = ({ usage }) => {
  const [anchorEl, setAnchorEl] = useState(null);
  const total = formatTokens(usage.total);

  return (
    <>
      <Tooltip title="Tokens used">
        <ButtonBase
          onClick={(event) => setAnchorEl(event.currentTarget)}
          aria-haspopup="dialog"
          aria-expanded={Boolean(anchorEl)}
          aria-label={`Tokens used: ${total}`}
          sx={titleBarButtonSx}
        >
          <DataUsageIcon sx={{ fontSize: 15 }} />
          <Box component="span" sx={{ fontWeight: 500 }}>
            {total}
          </Box>
          {usage.context?.warning && (
            <Box
              component="span"
              role="img"
              aria-label="Context almost full"
              title="Context almost full"
              sx={{ width: 6, height: 6, bgcolor: 'warning.main', borderRadius: '50%' }}
            />
          )}
          {/* No chevron: with the subagents button beside it, the title would not fit the drawer. */}
        </ButtonBase>
      </Tooltip>
      <Popover
        open={Boolean(anchorEl)}
        anchorEl={anchorEl}
        onClose={() => setAnchorEl(null)}
        anchorOrigin={{ vertical: 'bottom', horizontal: 'right' }}
        transformOrigin={{ vertical: 'top', horizontal: 'right' }}
        slotProps={{
          paper: {
            'aria-label': 'Tokens used',
            sx: { width: 320, maxWidth: 'calc(100vw - 16px)', p: 0.75, mt: 0.5 },
          },
        }}
      >
        <Typography sx={{ ...kickerSx, px: 1, py: 0.5 }}>Tokens used</Typography>
        <UsageRow
          label="Input"
          detail={`${usage.cachedPercent}% cached`}
          value={formatTokens(usage.input)}
        />
        <UsageRow
          label="Output"
          detail={usage.reasoning > 0 ? `${formatTokens(usage.reasoning)} reasoning` : null}
          value={formatTokens(usage.output)}
        />
        {usage.subagents && (
          <UsageRow
            label="Subagents"
            detail={plural(usage.subagents.chats, 'chat')}
            value={formatTokens(usage.subagents.total)}
          />
        )}
        <UsageRow strong label="Total" detail={plural(usage.requests, 'request')} value={total} />
        {usage.context && <ContextRow context={usage.context} />}

        {usage.turns.length > 0 && (
          <>
            <Typography
              sx={{
                ...kickerSx,
                px: 1,
                pt: 1,
                pb: 0.5,
                mt: 0.5,
                borderTop: 1,
                borderColor: 'divider',
              }}
            >
              By turn
            </Typography>
            <Box
              component="ul"
              sx={{ listStyle: 'none', m: 0, p: 0, maxHeight: 260, overflowY: 'auto' }}
            >
              {usage.turns.map((turn) => (
                <TurnRow key={turn.turnId} turn={turn} />
              ))}
            </Box>
          </>
        )}
      </Popover>
    </>
  );
};

export default ChatUsageMenu;
