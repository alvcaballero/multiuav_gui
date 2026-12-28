import { createTheme, darken, lighten } from '@mui/material/styles';
import { grey, teal } from '@mui/material/colors';
import { themeOptions } from '../../common/theme';
import { STATUS, contrastText } from '../../common/theme/palette';

/**
 * The assistant panel's theme: the APP's theme, with the variants the panel needs and its density.
 *
 * It has no colour and no font of its own. Every colour below is derived from the app — its
 * `primary`, its `STATUS`, its toolbar, MUI's grey and teal scales — so when the app changes, the
 * panel follows. The font is the app's (`FONT_FAMILY` in common/theme).
 *
 * What the panel adds is vocabulary, not identity: a state needs a tint behind it, a border, a tag
 * and readable text on each, which the app palette does not spell out. The meaning is the app's:
 * blue `primary` is the operator (their messages, the main actions), `running` is anything in
 * progress (STATUS.running, like a running task), green `success` approved / done, amber `warning`
 * waiting on the operator, red `error` rejected or failed. Only `subagent` (teal, a subagent that
 * finished) has no app counterpart.
 *
 * What it keeps of its own is density: a narrow side panel full of rows, so smaller buttons without
 * capitals, smaller chips and text.
 *
 * It is given to the panel through a nested ThemeProvider. A ThemeProvider given an object REPLACES
 * the outer theme, so this one is built from the app's own options (`themeOptions`): inside the
 * panel `theme.dimensions` and every app palette entry still exist. Built from options, not merged
 * into a finished theme (`createTheme(outer, …)`): that merge happens after MUI has expanded the
 * typography variants and the palette, so sizes would not reach `body1` and the like.
 */

export const MONO_FONT = 'ui-monospace, Menlo, monospace';

/** The small uppercase label of the panel (section kickers, INPUT/OUTPUT, group names). */
export const kickerSx = {
  fontSize: 11,
  fontWeight: 600,
  letterSpacing: '0.12em',
  textTransform: 'uppercase',
  color: 'grey.700',
  lineHeight: 1.3,
};

/** A title bar button that carries a value and opens a popover (the subagents, the tokens used). */
export const titleBarButtonSx = {
  display: 'flex',
  alignItems: 'center',
  gap: 0.625,
  height: 30,
  px: 1,
  mr: 0.5,
  border: 1,
  borderColor: 'titleBar.control',
  borderRadius: '3px',
  fontSize: 12.5,
  '&:hover': { bgcolor: 'titleBar.hover' },
};

/**
 * Off-screen transcript rows are skipped by the browser instead of laid out, styled and painted.
 * `content-visibility: auto` is what buys that; the paired `contain-intrinsic-size` is what makes it
 * safe, because a skipped row would otherwise collapse to zero height and wreck the scrollbar. Its
 * `auto` keyword means the placeholder size is only a guess until the row has been rendered once —
 * after that the browser reuses the real height it remembers, so the scroll position stays put.
 *
 * Preferred over windowing because the rows stay in the DOM: find-in-page, selecting and copying a
 * whole conversation, and the scroll anchoring in `loadOlderMessages` all keep working.
 */
export const OFFSCREEN_SKIP = { contentVisibility: 'auto' };

/** A scale around `main`: 100–400 are tints of it (backgrounds, borders), 700–800 darker (text, icons). */
const scale = (main) => ({
  100: lighten(main, 0.92),
  200: lighten(main, 0.84),
  300: lighten(main, 0.7),
  400: lighten(main, 0.5),
  600: main,
  700: darken(main, 0.15),
  800: darken(main, 0.3),
  main,
  contrastText: contrastText(main),
});

/** The variants of a state colour: a tint behind it, a border, a tag background, text on a light ground. */
const tones = (main) => ({
  main,
  contrastText: contrastText(main),
  tint: lighten(main, 0.92),
  tag: lighten(main, 0.85),
  border: lighten(main, 0.55),
  rowBorder: lighten(main, 0.7),
  text: darken(main, 0.2),
});

const app = themeOptions();
const { toolbar } = app.palette;

/** Waiting for the operator. Amber is light: its text and icon are darkened to read on white. */
const attentionTones = (main) => ({
  ...tones(main),
  dark: darken(main, 0.5),
  text: darken(main, 0.5),
  icon: darken(main, 0.25),
  tagText: contrastText(main),
});

/**
 * The panel has two looks, the same panel in both: only the colours of this palette change (and
 * `chatVariant`, which the message renderer reads to pick its blocks). The title bar and the
 * composer keep their layout.
 *
 * - `modern`: the app's own colours, as above. The default.
 * - `classic`: the panel as it was before the redesign of 2026-10-22 — a violet title bar, blue
 *   "Run" blocks, green "Result" blocks. It has colours of its own, so it does not follow the app.
 */
const PALETTES = {
  modern: () => ({
    // The operator and the main actions: the app's primary, with a scale for tints.
    primary: scale(app.palette.primary.main),
    /** The operator's bubble in the classic look: here, the primary. */
    userBubble: {
      main: app.palette.primary.main,
      contrastText: contrastText(app.palette.primary.main),
    },
    /** In progress: a tool call, a subagent. STATUS.running, as a running task. */
    running: tones(STATUS.running),
    /** Approved, done. */
    success: tones(STATUS.done),
    /** Rejected, failed. */
    error: tones(STATUS.failed),
    warning: attentionTones(STATUS.attention),
    /** A subagent that finished. The one state the app has no colour for: MUI's teal. */
    subagent: {
      main: teal[600],
      text: teal[700],
      border: teal[200],
      tint: lighten(teal[600], 0.96),
      strip: teal[50],
    },
    background: {
      ...app.palette.background,
      /** Code blocks, tables, quoted tasks. */
      surface: grey[200],
    },
    /** The panel's title bar: the app's toolbar colours, its text and icons the panel's own. */
    titleBar: {
      main: toolbar.bottom,
      hover: toolbar.hover,
      border: toolbar.border,
      control: toolbar.border,
      text: 'inherit',
      subtitle: grey[700],
    },
  }),
  classic: () => {
    const violet = '#673ab7';
    return {
      primary: scale(violet),
      /** The operator's bubble: blue, as before the redesign (the rest of the look is violet). */
      userBubble: { main: '#1976d2', contrastText: '#ffffff' },
      running: tones('#2196f3'),
      success: tones('#4caf50'),
      error: tones('#f44336'),
      warning: attentionTones(STATUS.attention),
      subagent: {
        main: '#7b1fa2',
        text: '#6a1b9a',
        border: lighten('#7b1fa2', 0.6),
        tint: lighten('#7b1fa2', 0.96),
        strip: lighten('#7b1fa2', 0.9),
      },
      background: {
        ...app.palette.background,
        default: '#fafafa',
        paper: '#ffffff',
        surface: grey[200],
      },
      titleBar: {
        main: violet,
        hover: 'rgba(255, 255, 255, 0.16)',
        border: darken(violet, 0.2),
        control: 'rgba(255, 255, 255, 0.45)',
        text: '#ffffff',
        subtitle: 'rgba(255, 255, 255, 0.8)',
      },
    };
  },
};

const buildChatTheme = (variant) =>
  createTheme({
    ...app,
    chatVariant: variant,
    palette: { ...app.palette, ...PALETTES[variant]() },
    ...panelOptions,
  });

/** The looks the operator can pick between, in the order of the menu. */
export const CHAT_THEME_OPTIONS = [
  { id: 'modern', label: 'Current', description: "Takes the app's colours" },
  { id: 'classic', label: 'Classic', description: 'Violet, with Run / Result blocks' },
];

export const DEFAULT_CHAT_THEME = 'classic';

const panelOptions = {
  typography: {
    ...app.typography,
    fontSize: 14,
    body1: { fontSize: 14, lineHeight: 1.5 },
    body2: { fontSize: 13, lineHeight: 1.45 },
    caption: { fontSize: 12, lineHeight: 1.4 },
    button: { textTransform: 'none', fontWeight: 500, fontSize: 13 },
  },
  // Per component, the panel's entry replaces the app's (its 40px buttons, its outlined-input
  // background, its 500ms tooltip delay); the app's others (Snackbar, ...) still apply. Colours
  // come from the theme being built, through the style callbacks.
  components: {
    ...app.components,
    MuiButtonBase: {
      styleOverrides: {
        root: ({ theme }) => ({
          '&.Mui-focusVisible': {
            outline: `2px solid ${theme.palette.primary.main}`,
            outlineOffset: 2,
          },
        }),
      },
    },
    MuiButton: {
      defaultProps: { disableElevation: true },
      styleOverrides: {
        root: { minHeight: 34, paddingInline: 14 },
        sizeSmall: { minHeight: 30, paddingInline: 10 },
        // A secondary action reads as neutral, not as a second primary.
        outlinedPrimary: ({ theme }) => ({
          borderColor: theme.palette.divider,
          color: theme.palette.text.primary,
        }),
      },
    },
    MuiIconButton: {
      styleOverrides: { root: ({ theme }) => ({ color: theme.palette.text.primary }) },
    },
    MuiChip: {
      styleOverrides: { root: { height: 22, fontSize: 12, borderRadius: 3 } },
    },
    MuiPaper: {
      styleOverrides: { root: { backgroundImage: 'none' } },
    },
    MuiMenu: {
      styleOverrides: {
        paper: ({ theme }) => ({
          border: `1px solid ${theme.palette.divider}`,
          boxShadow: theme.shadows[4],
        }),
      },
    },
    MuiPopover: {
      styleOverrides: {
        paper: ({ theme }) => ({
          border: `1px solid ${theme.palette.divider}`,
          boxShadow: theme.shadows[4],
        }),
      },
    },
    MuiMenuItem: {
      styleOverrides: { root: { fontSize: 13.5 } },
    },
    // The app makes every form control small; the panel's inputs keep their size.
    MuiFormControl: {
      defaultProps: { size: 'medium' },
    },
    MuiOutlinedInput: {
      styleOverrides: {
        notchedOutline: ({ theme }) => ({ borderColor: theme.palette.divider }),
        root: ({ theme }) => ({ backgroundColor: theme.palette.background.paper }),
      },
    },
    MuiTooltip: {
      styleOverrides: { tooltip: { fontSize: 12 } },
    },
  },
};

/** One theme per look, built once. `chatVariant` on each tells the transcript which blocks to draw. */
export const chatThemes = Object.fromEntries(
  CHAT_THEME_OPTIONS.map(({ id }) => [id, buildChatTheme(id)]),
);
