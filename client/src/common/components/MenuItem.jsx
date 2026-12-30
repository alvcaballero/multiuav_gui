import { use } from 'react';
import { makeStyles } from 'tss-react/mui';
import { ListItemButton, ListItemIcon, ListItemText, Tooltip } from '@mui/material';
import { Link } from 'react-router-dom';
import { PageLayoutMiniContext } from './PageLayout';

const useStyles = makeStyles()(() => ({
  menuItemText: {
    whiteSpace: 'nowrap',
  },
}));

const MenuItem = ({ title, link, icon, selected }) => {
  const { classes } = useStyles();
  const miniVariant = use(PageLayoutMiniContext);

  return (
    <Tooltip title={miniVariant ? title : ''} placement="right" disableHoverListener={!miniVariant}>
      <ListItemButton key={link} component={Link} to={link} selected={selected}>
        <ListItemIcon>{icon}</ListItemIcon>
        <ListItemText primary={title} className={classes.menuItemText} />
      </ListItemButton>
    </Tooltip>
  );
};

export default MenuItem;
