export default {
  MuiUseMediaQuery: {
    defaultProps: {
      noSsr: true,
    },
  },
  MuiOutlinedInput: {
    styleOverrides: {
      root: ({ theme }) => ({
        backgroundColor: theme.palette.background.default,
      }),
    },
  },
  MuiButton: {
    styleOverrides: {
      sizeMedium: {
        height: '40px',
      },
    },
  },
  MuiFormControl: {
    defaultProps: {
      size: 'small',
    },
  },
  MuiSnackbar: {
    defaultProps: {
      anchorOrigin: {
        vertical: 'bottom',
        horizontal: 'center',
      },
    },
  },
  MuiTooltip: {
    defaultProps: {
      enterDelay: 500,
      enterNextDelay: 500,
    },
  },
  MuiAccordion: {
    defaultProps: {
      variant: 'outlined',
      disableGutters: true,
    },
    styleOverrides: {
      root: ({ theme }) => ({
        borderRadius: theme.shape.borderRadius,
        '&::before': {
          display: 'none',
        },
      }),
    },
  },
  MuiAccordionSummary: {
    styleOverrides: {
      root: ({ theme }) => ({
        minHeight: 42,
        paddingInline: theme.spacing(1.5),
        '&.Mui-expanded': {
          minHeight: 42,
        },
      }),
      content: ({ theme }) => ({
        marginBlock: theme.spacing(0.75),
        alignItems: 'center',
        gap: theme.spacing(1),
        minWidth: 0,
        '&.Mui-expanded': {
          marginBlock: theme.spacing(0.75),
        },
        // Uniform typography across all AccordionSummary headers: primary titles share
        // one size & medium weight, while captions remain subtle secondary metadata.
        '& > .MuiTypography-body1, & > .MuiTypography-body2': {
          fontSize: '0.875rem',
          fontWeight: 400,
          lineHeight: 1.4,
        },
        '& > .MuiTypography-caption': {
          fontSize: '0.75rem',
          fontWeight: 400,
          lineHeight: 1.4,
        },
      }),
    },
  },
  MuiAccordionDetails: {
    styleOverrides: {
      root: ({ theme }) => ({
        padding: theme.spacing(1.25, 1.5, 1.5),
      }),
    },
  },
};
