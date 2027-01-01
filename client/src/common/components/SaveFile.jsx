import { useState } from 'react';
import { useSelector } from 'react-redux';
import {
  Alert,
  Card,
  CardContent,
  Typography,
  CardActions,
  IconButton,
  FormControl,
  InputLabel,
  MenuItem,
  Select,
  TextField,
  Button,
} from '@mui/material';
import CloseIcon from '@mui/icons-material/Close';
import { makeStyles } from 'tss-react/mui';

import YAML from 'yaml';

import { routeMeta } from '../util/elevationProfile';
import { missionKml, routesWithoutGround } from '../util/missionKml';
import { routeColor, routeColorKey, toKmlColor } from '../util/styles/routeColors';

const useStyles = makeStyles()((theme) => ({
  card: {
    pointerEvents: 'auto',
    width: '500px',
    minHeight: '180px',
  },
  media: {
    height: theme.dimensions.popupImageHeight,
    display: 'flex',
    justifyContent: 'flex-end',
    alignItems: 'flex-start',
  },
  mediaButton: {
    color: theme.palette.colors.white,
    mixBlendMode: 'difference',
  },
  header: {
    display: 'flex',
    justifyContent: 'space-between',
    alignItems: 'center',
    padding: theme.spacing(1, 1, 0, 2),
  },
  content: {
    paddingTop: '15px',
    paddingBottom: theme.spacing(1),
  },
  negative: {
    color: theme.palette.colors.negative,
  },
  icon: {
    width: '25px',
    height: '25px',
    filter: 'brightness(0) invert(1)',
  },
  table: {
    '& .MuiTableCell-sizeSmall': {
      paddingLeft: 0,
      paddingRight: 0,
    },
  },
  cell: {
    borderBottom: 'none',
  },
  actions: {
    justifyContent: 'center',
  },
  root: {
    pointerEvents: 'none',
    position: 'fixed',
    zIndex: 6,
    left: '50%',
    top: '40%',
    transform: 'translateX(-50%)',
  },
}));

// The ground (m over the sea) of each route's takeoff, null where it is not known. The whole routes are sent: a takeoff
// may be where the vehicle's task before ended, and the server has already asked for the ground of what is on the chart.
const takeoffGrounds = async (routes) => {
  try {
    const response = await fetch('/api/map/elevation', {
      method: 'POST',
      headers: { Accept: 'application/json', 'Content-Type': 'application/json' },
      body: JSON.stringify({
        routes: routes.map(({ wp }) => wp.map(({ pos }) => pos)),
        routeMeta: routes.map(routeMeta),
      }),
    });
    const { routes: summaries } = response.ok ? await response.json() : {};
    return routes.map((_, i) => summaries?.[i]?.homeElevation ?? null);
  } catch {
    return routes.map(() => null); // the server is not reachable: the file is still saved, with its warning
  }
};

const SaveFile = ({ SetOpenSave }) => {
  const { classes } = useStyles();
  const mission = useSelector((state) => state.mission);
  // the tasks the last KML has without their height over the sea
  const [withoutGround, setWithoutGround] = useState([]);

  const [fileType, setFileType] = useState('yaml');
  const [fileName, setFileName] = useState(mission.name);

  const saveMission = async () => {
    let fileData;
    let archivetype = 'text/plain';
    setWithoutGround([]);
    if (fileType == 'yaml') {
      let yamlmission = { version: '3' }; //JSON.parse(JSON.stringify(mission));
      yamlmission['name'] = mission.name;
      yamlmission['description'] = mission.description;
      yamlmission['route'] = mission.route;
      fileData = YAML.stringify(yamlmission);
    }
    if (fileType == 'kml') {
      archivetype = 'application/xml';
      const homes = await takeoffGrounds(mission.route);
      const colors = mission.route.map((elem, elem_n) =>
        toKmlColor(routeColor(routeColorKey(elem, elem_n))),
      );
      fileData = missionKml(mission.route, homes, colors);
      setWithoutGround(routesWithoutGround(mission.route, homes));
    }
    if (fileType == 'plan') {
      archivetype = 'application/json';
      let planmission = { fileType: 'Plan' }; //JSON.parse(JSON.stringify(mission));
      planmission['geoFence'] = {
        circles: [],
        polygons: [],
        version: 2,
      };
      planmission['groundStation'] = 'QGroundControl';
      planmission['mission'] = {};
      planmission['mission']['cruiseSpeed'] = mission.route[0].attributes.idle_vel;
      planmission['mission']['firmwareType'] = 12;
      planmission['mission']['globalPlanAltitudeMode'] = 0;
      planmission['mission']['hoverSpeed'] = 5;
      planmission['mission']['items'] = [];
      mission.route.map((elem) => {
        elem.wp.map((mywp, mywp_n, mywp_list) => {
          let aux = {
            AMSLAltAboveTerrain: null,
            Altitude: mywp.pos[2],
            AltitudeMode: 1,
            autoContinue: true,
            command: 16,
            doJumpId: 1,
            frame: 3,
            params: [0, 0, 0, null, mywp.pos[0], mywp.pos[1], mywp.pos[2]],
            type: 'SimpleItem',
          };
          if (mywp_n == 0) {
            aux['command'] = 84;
            planmission['mission']['plannedHomePosition'] = [mywp.pos[0], mywp.pos[1], mywp.pos[2]];
          }
          mywp_n + 1 == mywp_list.length ? (aux['command'] = 84) : null;
          planmission['mission']['items'].push(aux);
        });
      });
      planmission['mission']['vehicleType'] = 20;
      planmission['mission']['version'] = 2;
      planmission['rallyPoints'] = {
        points: [],
        version: 2,
      };
      planmission['version'] = 1;
      fileData = JSON.stringify(planmission);
    }
    if (fileType == 'waypoint') {
      let xmlString = 'QGC WPL 110\n';
      mission.route.map((elem) => {
        elem.wp.map((mywp, mywp_n) => {
          if (mywp_n == 0) {
            xmlString += `${mywp_n}\t1\t0\t16\t0\t0\t0\t0\t${mywp.pos[0]}\t${mywp.pos[1]}\t${mywp.pos[2]}\t1\n`;
          } else {
            xmlString += `${mywp_n}\t0\t0\t16\t0\t0\t0\t0\t${mywp.pos[0]}\t${mywp.pos[1]}\t${mywp.pos[2]}\t1\n`;
          }
        });
      });
      fileData = xmlString;
    }

    const blob = new Blob([fileData], { type: archivetype });
    const url = URL.createObjectURL(blob);
    const link = document.createElement('a');
    link.download = mission.name + '.' + fileType;
    link.href = url;
    link.click();
  };

  const closeSaveMission = () => {
    SetOpenSave(false);
  };

  return (
    <div className={classes.root}>
      <Card elevation={3} className={classes.card}>
        <div className={classes.header}>
          <Typography variant="body2" color="textSecondary">
            Save plan
          </Typography>
          <IconButton size="small" onClick={closeSaveMission} onTouchStart={closeSaveMission}>
            <CloseIcon fontSize="small" />
          </IconButton>
        </div>

        <CardContent className={classes.content}>
          <TextField
            required
            label="Plan name"
            variant="standard"
            value={fileName ? fileName : ' '}
            onChange={(event) => setFileName(event.target.value)}
            style={{ width: '300px', marginRight: '5px' }}
          />

          <FormControl>
            <InputLabel>File type</InputLabel>
            <Select
              label="File type"
              value={fileType}
              onChange={(e) => setFileType(e.target.value)}
              sx={{ width: '120px' }}
            >
              {['yaml', 'kml', 'waypoint', 'plan'].map((item) => (
                <MenuItem key={item} value={item}>
                  {item}
                </MenuItem>
              ))}
            </Select>
          </FormControl>
          {withoutGround.length > 0 && (
            <Alert severity="warning" sx={{ mt: 1 }}>
              {`No terrain elevation at the takeoff of ${withoutGround.join(', ')}: the KML has those heights over the ground, not over the sea.`}
            </Alert>
          )}
        </CardContent>
        <CardActions classes={{ root: classes.actions }} disableSpacing>
          <Button onClick={saveMission}>Save plan</Button>
        </CardActions>
      </Card>
    </div>
  );
};
export default SaveFile;
