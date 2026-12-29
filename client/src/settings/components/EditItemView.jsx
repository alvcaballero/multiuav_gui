import { useNavigate, useParams } from 'react-router-dom';
import {
  Container,
  Button,
  Accordion,
  AccordionDetails,
  AccordionSummary,
  Skeleton,
  Typography,
  TextField,
} from '@mui/material';
import { useCatch, useAsyncTask } from '../../reactHelper';
import PageLayout from '../../common/components/PageLayout';
import useSettingsStyles from '../common/useSettingsStyles';

const EditItemView = ({
  children,
  endpoint,
  item,
  setItem,
  defaultItem,
  validate,
  onItemSaved,
  menu,
  breadcrumbs,
  // Where the item is loaded from, when it is not where it is saved (`/api/${endpoint}/${id}`).
  loadPath,
  // Where the item is saved, when POST/PUT needs a custom URL (e.g. POST /api/category/:name).
  savePath,
}) => {
  const navigate = useNavigate();
  const { classes } = useSettingsStyles();

  const { id } = useParams();

  useAsyncTask(async () => {
    if (!item) {
      if (id) {
        const response = await fetch(loadPath ? loadPath(id) : `/api/${endpoint}/${id}`);
        if (response.ok) {
          setItem(await response.json());
        } else {
          throw Error(await response.text());
        }
      } else {
        setItem(defaultItem || {});
      }
    }
  }, [id, item, defaultItem, endpoint, setItem, loadPath]);

  const handleSave = useCatch(async () => {
    const url = savePath ? savePath(id, item) : id ? `/api/${endpoint}/${id}` : `/api/${endpoint}`;

    const response = await fetch(url, {
      method: !id ? 'POST' : 'PUT',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(item),
    });

    if (response.ok) {
      if (onItemSaved) {
        onItemSaved(await response.json());
      }
      navigate(-1);
    } else {
      throw Error(await response.text());
    }
  });

  return (
    <PageLayout menu={menu} breadcrumbs={breadcrumbs}>
      <Container maxWidth="xl" className={classes.container}>
        {item ? (
          children
        ) : (
          <Accordion defaultExpanded>
            <AccordionSummary>
              <Typography variant="subtitle1">
                <Skeleton width="10em" />
              </Typography>
            </AccordionSummary>
            <AccordionDetails>
              {[...Array(3)].map((_, i) => (
                <Skeleton key={-i} width="100%">
                  <TextField />
                </Skeleton>
              ))}
            </AccordionDetails>
          </Accordion>
        )}
        <div className={classes.buttons}>
          <Button
            type="button"
            color="primary"
            variant="outlined"
            onClick={() => navigate(-1)}
            disabled={!item}
          >
            {'Cancel'}
          </Button>
          <Button
            type="button"
            color="primary"
            variant="contained"
            onClick={handleSave}
            disabled={!item || !validate()}
          >
            {'Save'}
          </Button>
        </div>
      </Container>
    </PageLayout>
  );
};

export default EditItemView;
