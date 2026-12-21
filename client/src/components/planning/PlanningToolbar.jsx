import { IconButton, Toolbar, Tooltip, Typography } from '@mui/material';
import ArrowBackIcon from '@mui/icons-material/ArrowBack';
import SaveAltIcon from '@mui/icons-material/SaveAlt';
import DeleteIcon from '@mui/icons-material/Delete';
import UploadFileIcon from '@mui/icons-material/UploadFile';
import { makeStyles } from 'tss-react/mui';

const useStyles = makeStyles()((theme) => ({
  toolbar: {
    display: 'flex',
    alignItems: 'center',
    gap: theme.spacing(0.25),
    minHeight: 44,
    paddingInline: theme.spacing(1),
    borderBottom: `2px solid ${theme.palette.panel.headerBorder}`,
    flexShrink: 0,
  },
  title: {
    flexGrow: 1,
    fontWeight: 600,
    minWidth: 0,
  },
  fileInput: {
    display: 'none',
  },
}));

const PlanningToolbar = ({ onBack, onSave, onDelete, onReadFile }) => {
  const { classes } = useStyles();

  return (
    <Toolbar variant="dense" disableGutters className={classes.toolbar}>
      <Tooltip title="Back">
        <IconButton size="small" onClick={onBack}>
          <ArrowBackIcon fontSize="small" />
        </IconButton>
      </Tooltip>
      <Typography variant="subtitle1" noWrap className={classes.title}>
        Planning
      </Typography>
      <Tooltip title="Save planning">
        <IconButton size="small" onClick={onSave}>
          <SaveAltIcon fontSize="small" />
        </IconButton>
      </Tooltip>
      <Tooltip title="Clear planning">
        <IconButton size="small" onClick={onDelete}>
          <DeleteIcon fontSize="small" />
        </IconButton>
      </Tooltip>
      <label htmlFor="upload-planning-file">
        <input
          accept=".yaml, .plan, .waypoint, .kml"
          id="upload-planning-file"
          type="file"
          className={classes.fileInput}
          onChange={onReadFile}
        />
        <Tooltip title="Import planning">
          <IconButton size="small" component="span">
            <UploadFileIcon fontSize="small" />
          </IconButton>
        </Tooltip>
      </label>
    </Toolbar>
  );
};

export default PlanningToolbar;
