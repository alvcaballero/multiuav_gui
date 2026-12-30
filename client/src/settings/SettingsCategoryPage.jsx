import { useEffect, useState } from 'react';
import { useNavigate } from 'react-router-dom';
import { Table, TableRow, TableCell, TableHead, TableBody, IconButton, Fab } from '@mui/material';
import Tooltip from '@mui/material/Tooltip';
import AddIcon from '@mui/icons-material/Add';
import EditIcon from '@mui/icons-material/Edit';
import DeleteIcon from '@mui/icons-material/Delete';
import { useCatchCallback } from '../reactHelper';
import PageLayout from '../common/components/PageLayout';
import SettingsMenu from './components/SettingsMenu';
import TableShimmer from '../common/components/TableShimmer';
import SearchHeader from './components/SearchHeader';
import { filterByKeyword } from './components/filterByKeyword';
import useSettingsStyles from './common/useSettingsStyles';
import RemoveDialog from '../common/components/RemoveDialog';

const SettingsCategoryPage = () => {
  const { classes } = useSettingsStyles();
  const navigate = useNavigate();

  const [items, setItems] = useState([]);
  const [searchKeyword, setSearchKeyword] = useState('');
  const [loading, setLoading] = useState(false);
  const [removing, setRemoving] = useState(false);
  const [myCategory, setMyCategory] = useState(null);

  const loadItems = useCatchCallback(async () => {
    setLoading(true);
    try {
      const response = await fetch(`/api/category`);
      if (response.ok) {
        setItems(await response.json());
      } else {
        throw Error(await response.text());
      }
    } finally {
      setLoading(false);
    }
  }, []);

  useEffect(() => {
    loadItems();
  }, [loadItems]);

  const handleEdit = (item) => {
    navigate(`/settings/category/${item}`);
  };

  const handleRemove = (item) => {
    setMyCategory(item);
    setRemoving(true);
  };

  const handleRemoveResult = (removed) => {
    setMyCategory(null);
    setRemoving(false);
    if (removed) loadItems();
  };

  return (
    <>
      <PageLayout menu={<SettingsMenu />} breadcrumbs={['Settings', 'Category']}>
        <SearchHeader keyword={searchKeyword} setKeyword={setSearchKeyword} />
        <Table className={classes.table} sx={{ mb: 10 }}>
          <TableHead>
            <TableRow>
              <TableCell>{'Id'}</TableCell>
              <TableCell>{'Name'}</TableCell>
              <TableCell className={classes.columnAction} />
            </TableRow>
          </TableHead>
          <TableBody>
            {!loading ? (
              items.reduce((rows, item) => {
                if (!filterByKeyword(searchKeyword)(item)) return rows;
                const indexItem = rows.length;
                rows.push(
                  <TableRow key={item}>
                    <TableCell>{indexItem}</TableCell>
                    <TableCell>{item}</TableCell>
                    <TableCell className={classes.columnAction} padding="none">
                      <div className={classes.row}>
                        <Tooltip title={'Edit'}>
                          <IconButton size="small" onClick={() => handleEdit(item)}>
                            <EditIcon fontSize="small" />
                          </IconButton>
                        </Tooltip>
                        <Tooltip title={'Remove'}>
                          <IconButton size="small" onClick={() => handleRemove(item)}>
                            <DeleteIcon fontSize="small" />
                          </IconButton>
                        </Tooltip>
                      </div>
                    </TableCell>
                  </TableRow>,
                );
                return rows;
              }, [])
            ) : (
              <TableShimmer columns={3} endAction />
            )}
          </TableBody>
        </Table>
        <Tooltip title="Add category">
          <Fab
            color="primary"
            size="medium"
            onClick={() => navigate('/settings/category/new')}
            sx={{ position: 'fixed', bottom: 24, right: 24 }}
          >
            <AddIcon />
          </Fab>
        </Tooltip>
      </PageLayout>
      {myCategory && (
        <RemoveDialog
          open={removing}
          endpoint="category"
          itemId={myCategory}
          onResult={handleRemoveResult}
        />
      )}
    </>
  );
};

export default SettingsCategoryPage;
